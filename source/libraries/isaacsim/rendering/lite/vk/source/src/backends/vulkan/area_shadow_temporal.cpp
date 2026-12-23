// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "area_shadow_temporal.h"

#include "area_shadow_temporal_comp.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace ovr::detail {
namespace {
void check(VkResult result) {
  if (result != VK_SUCCESS)
    throw std::runtime_error("Area shadow temporal Vulkan error " + std::to_string(result));
}
void barrier(VkCommandBuffer cmd, VkPipelineStageFlags2 source, VkAccessFlags2 sourceAccess,
             VkPipelineStageFlags2 target, VkAccessFlags2 targetAccess) {
  VkMemoryBarrier2 memory{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  memory.srcStageMask = source;
  memory.srcAccessMask = sourceAccess;
  memory.dstStageMask = target;
  memory.dstAccessMask = targetAccess;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.memoryBarrierCount = 1;
  dependency.pMemoryBarriers = &memory;
  vkCmdPipelineBarrier2(cmd, &dependency);
}
struct Parameters {
  float current[16], previous[16];
  uint32_t extent[4];
  uint32_t offsets[4];
  float control[4];
  uint32_t frame[4];
  float spatial[4];
};
static_assert(sizeof(Parameters) == 208);
} // namespace
struct AreaShadowTemporal::Impl {
  VkPhysicalDevice physical{};
  VkDevice device{};
  AreaShadowTemporalOptions options;
  VkDescriptorSetLayout setLayout{};
  VkPipelineLayout layout{};
  VkPipeline pipeline{};
  VkDescriptorPool pool{};
  struct Slot {
    VkDescriptorSet set{};
    VkBuffer parameters{};
    VkDeviceMemory parametersMemory{};
    void *mapped{};
  };
  std::vector<Slot> slots;
  VkBuffer history{};
  VkDeviceMemory historyMemory{};
  VkDeviceSize historyBytes{};
  // The previous frame's instance transforms, copied after each frame's passes.
  VkBuffer transforms{};
  VkDeviceMemory transformsMemory{};
  VkDeviceSize transformsBytes{};
  uint32_t transformsCount{};
  uint32_t width{}, height{}, lights{}, parity{};
  bool valid{};
  std::array<float, 16> previous{};
  uint32_t memoryType(uint32_t bits, VkMemoryPropertyFlags flags) const {
    VkPhysicalDeviceMemoryProperties memory;
    vkGetPhysicalDeviceMemoryProperties(physical, &memory);
    for (uint32_t type = 0; type < memory.memoryTypeCount; ++type)
      if ((bits & (1u << type)) && (memory.memoryTypes[type].propertyFlags & flags) == flags)
        return type;
    throw std::runtime_error("Area shadow temporal memory unavailable");
  }
  void allocate(VkDeviceSize bytes, VkBufferUsageFlags usage, VkMemoryPropertyFlags flags,
                VkBuffer &buffer, VkDeviceMemory &memory) {
    VkBufferCreateInfo create{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    create.size = bytes;
    create.usage = usage;
    check(vkCreateBuffer(device, &create, nullptr, &buffer));
    VkMemoryRequirements required;
    vkGetBufferMemoryRequirements(device, buffer, &required);
    VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    allocation.allocationSize = required.size;
    allocation.memoryTypeIndex = memoryType(required.memoryTypeBits, flags);
    check(vkAllocateMemory(device, &allocation, nullptr, &memory));
    check(vkBindBufferMemory(device, buffer, memory, 0));
  }
  void releaseHistory() {
    if (history) vkDestroyBuffer(device, history, nullptr);
    if (historyMemory) vkFreeMemory(device, historyMemory, nullptr);
    history = {};
    historyMemory = {};
    historyBytes = 0;
  }
  ~Impl() {
    releaseHistory();
    if (transforms) vkDestroyBuffer(device, transforms, nullptr);
    if (transformsMemory) vkFreeMemory(device, transformsMemory, nullptr);
    for (auto &slot : slots) {
      if (slot.parameters) vkDestroyBuffer(device, slot.parameters, nullptr);
      if (slot.parametersMemory) vkFreeMemory(device, slot.parametersMemory, nullptr);
    }
    if (pipeline) vkDestroyPipeline(device, pipeline, nullptr);
    if (layout) vkDestroyPipelineLayout(device, layout, nullptr);
    if (pool) vkDestroyDescriptorPool(device, pool, nullptr);
    if (setLayout) vkDestroyDescriptorSetLayout(device, setLayout, nullptr);
  }
};
AreaShadowTemporal::AreaShadowTemporal(VkPhysicalDevice physical, VkDevice device,
                                       uint32_t frameCount, AreaShadowTemporalOptions options)
    : impl_(std::make_unique<Impl>()) {
  auto &p = *impl_;
  p.physical = physical;
  p.device = device;
  p.options = options;
  const VkDescriptorSetLayoutBinding bindings[]{
      {0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
      {1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
      {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
      {3, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
      {4, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
      {5, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
      {6, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr}};
  VkDescriptorSetLayoutCreateInfo setInfo{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
  setInfo.bindingCount = 7;
  setInfo.pBindings = bindings;
  check(vkCreateDescriptorSetLayout(device, &setInfo, nullptr, &p.setLayout));
  const VkPushConstantRange push{VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(uint32_t)};
  VkPipelineLayoutCreateInfo layoutInfo{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
  layoutInfo.setLayoutCount = 1;
  layoutInfo.pSetLayouts = &p.setLayout;
  layoutInfo.pushConstantRangeCount = 1;
  layoutInfo.pPushConstantRanges = &push;
  check(vkCreatePipelineLayout(device, &layoutInfo, nullptr, &p.layout));
  VkShaderModuleCreateInfo moduleInfo{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
  moduleInfo.codeSize = sizeof(area_shadow_temporal_comp_spv);
  moduleInfo.pCode = area_shadow_temporal_comp_spv;
  VkShaderModule module;
  check(vkCreateShaderModule(device, &moduleInfo, nullptr, &module));
  VkComputePipelineCreateInfo pipelineInfo{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
  pipelineInfo.layout = p.layout;
  pipelineInfo.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
  pipelineInfo.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
  pipelineInfo.stage.module = module;
  pipelineInfo.stage.pName = "main";
  const VkResult result =
      vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &pipelineInfo, nullptr, &p.pipeline);
  vkDestroyShaderModule(device, module, nullptr);
  check(result);
  const VkDescriptorPoolSize sizes[]{{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 4 * frameCount},
                                     {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 2 * frameCount},
                                     {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, frameCount}};
  VkDescriptorPoolCreateInfo poolInfo{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
  poolInfo.maxSets = frameCount;
  poolInfo.poolSizeCount = 3;
  poolInfo.pPoolSizes = sizes;
  check(vkCreateDescriptorPool(device, &poolInfo, nullptr, &p.pool));
  p.slots.resize(frameCount);
  for (auto &slot : p.slots) {
    VkDescriptorSetAllocateInfo allocate{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocate.descriptorPool = p.pool;
    allocate.descriptorSetCount = 1;
    allocate.pSetLayouts = &p.setLayout;
    check(vkAllocateDescriptorSets(device, &allocate, &slot.set));
    p.allocate(sizeof(Parameters), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
               VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
               slot.parameters, slot.parametersMemory);
    check(vkMapMemory(device, slot.parametersMemory, 0, VK_WHOLE_SIZE, 0, &slot.mapped));
  }
}
AreaShadowTemporal::~AreaShadowTemporal() = default;
void AreaShadowTemporal::record(VkCommandBuffer cmd, const Frame &frame) {
  auto &p = *impl_;
  if (!frame.width || !frame.height || !frame.lights) return;
  auto &slot = p.slots.at(frame.slot);
  const uint64_t pixels = uint64_t(frame.width) * frame.height;
  const uint64_t halfWords = pixels * (4 + frame.lights);
  const uint64_t words = 2 * halfWords + 2 * pixels * frame.lights;
  if (frame.width != p.width || frame.height != p.height || frame.lights != p.lights ||
      !p.history) {
    // A new extent or light count starts over. Growing the buffer waits for the device first:
    // earlier frames in flight may still read the old one (the visibility resources wait the same
    // way when they resize).
    if (words * 4 > p.historyBytes) {
      check(vkDeviceWaitIdle(p.device));
      p.releaseHistory();
      p.allocate(words * 4, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
                 p.history, p.historyMemory);
      p.historyBytes = words * 4;
    }
    p.width = frame.width;
    p.height = frame.height;
    p.lights = frame.lights;
    p.valid = false;
  }
  if (words > UINT32_MAX)
    throw std::invalid_argument("Area shadow temporal history exceeds 32-bit addressing");
  Parameters parameters{};
  std::memcpy(parameters.current, frame.viewProjection.data(), sizeof(parameters.current));
  std::memcpy(parameters.previous, p.valid ? p.previous.data() : frame.viewProjection.data(),
              sizeof(parameters.previous));
  parameters.extent[0] = frame.width;
  parameters.extent[1] = frame.height;
  parameters.extent[2] = frame.lights;
  parameters.extent[3] = p.parity;
  parameters.offsets[0] = frame.firstVisibilityFloat;
  parameters.offsets[1] = uint32_t(halfWords);
  parameters.offsets[2] = uint32_t(2 * halfWords);
  parameters.offsets[3] = uint32_t(2 * halfWords + pixels * frame.lights);
  parameters.control[0] = float(p.options.maximumSamples);
  parameters.control[1] = p.options.positionTolerance;
  parameters.control[2] = p.valid ? 1.f : 0.f;
  parameters.control[3] = p.options.relativeTolerance;
  parameters.spatial[0] = 1.f / std::sqrt(float(std::max(p.options.raySamples, 1u)));
  parameters.spatial[1] = 1.f / std::sqrt(float(std::max(p.options.specularRaySamples, 1u)));
  parameters.spatial[2] = p.options.specularRaySamples ? 1.f : 0.f;
  parameters.spatial[3] = frame.environmentPlane == ~0u ? -1.f : float(frame.environmentPlane);
  parameters.frame[0] = frame.serial;
  parameters.frame[2] = uint32_t(frame.freshPlanes);
  parameters.frame[3] = uint32_t(frame.freshPlanes >> 32);
  // The previous frame's transforms are this pass's copy of them (never another frame slot's
  // buffer, which the host may already be refilling); they are valid while the instance count is
  // unchanged.
  const VkDeviceSize transformBytes = VkDeviceSize(std::max(frame.instanceCount, 1u)) * 64;
  if (transformBytes > p.transformsBytes) {
    check(vkDeviceWaitIdle(p.device));
    if (p.transforms) vkDestroyBuffer(p.device, p.transforms, nullptr);
    if (p.transformsMemory) vkFreeMemory(p.device, p.transformsMemory, nullptr);
    p.allocate(transformBytes,
               VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
               VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, p.transforms, p.transformsMemory);
    p.transformsBytes = transformBytes;
    p.transformsCount = 0;
  }
  const bool moving = frame.instances && frame.instanceCount;
  parameters.frame[1] =
      moving && p.transformsCount == frame.instanceCount ? frame.instanceCount : 0;
  std::memcpy(slot.mapped, &parameters, sizeof(parameters));
  const VkDescriptorBufferInfo historyInfo{p.history, 0, words * 4};
  const VkDescriptorBufferInfo parameterInfo{slot.parameters, 0, sizeof(Parameters)};
  const VkDescriptorImageInfo images[]{
      {frame.sampler, frame.receiverPosition, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
      {frame.sampler, frame.receiverNormal, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL}};
  const VkDescriptorBufferInfo transformInfos[]{
      {moving ? frame.instances : p.transforms, 0, moving ? transformBytes : p.transformsBytes},
      {p.transforms, 0, p.transformsBytes}};
  VkWriteDescriptorSet writes[7]{};
  for (auto &write : writes) {
    write = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    write.dstSet = slot.set;
    write.descriptorCount = 1;
  }
  writes[0].dstBinding = 0;
  writes[0].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
  writes[0].pBufferInfo = &frame.visibility;
  writes[1].dstBinding = 1;
  writes[1].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
  writes[1].pImageInfo = &images[0];
  writes[2].dstBinding = 2;
  writes[2].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
  writes[2].pImageInfo = &images[1];
  writes[3].dstBinding = 3;
  writes[3].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
  writes[3].pBufferInfo = &historyInfo;
  writes[4].dstBinding = 4;
  writes[4].descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
  writes[4].pBufferInfo = &parameterInfo;
  for (uint32_t i = 0; i < 2; ++i) {
    writes[5 + i].dstBinding = 5 + i;
    writes[5 + i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    writes[5 + i].pBufferInfo = &transformInfos[i];
  }
  vkUpdateDescriptorSets(p.device, 7, writes, 0, nullptr);

  barrier(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_2_COPY_BIT,
          VK_ACCESS_2_SHADER_WRITE_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_SHADER_WRITE_BIT);
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.pipeline);
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.layout, 0, 1, &slot.set, 0,
                          nullptr);
  const uint32_t groupsX = (frame.width + 7) / 8, groupsY = (frame.height + 7) / 8;
  for (uint32_t mode = 0; mode < 3; ++mode) {
    vkCmdPushConstants(cmd, p.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(mode), &mode);
    vkCmdDispatch(cmd, groupsX, groupsY, 1);
    barrier(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_WRITE_BIT,
            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
            VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_SHADER_WRITE_BIT);
  }
  if (moving) {
    // Keep this frame's transforms for the next frame's reprojection.
    barrier(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_READ_BIT,
            VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT);
    const VkBufferCopy copy{0, 0, VkDeviceSize(frame.instanceCount) * 64};
    vkCmdCopyBuffer(cmd, frame.instances, p.transforms, 1, &copy);
    p.transformsCount = frame.instanceCount;
  } else
    p.transformsCount = 0;
  p.previous = frame.viewProjection;
  p.parity ^= 1u;
  p.valid = true;
}
bool AreaShadowTemporal::continues(uint32_t width, uint32_t height, uint32_t lights) const {
  const auto &p = *impl_;
  return p.valid && p.width == width && p.height == height && p.lights == lights;
}
} // namespace ovr::detail
