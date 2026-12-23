// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "sky_visibility.h"
#include "sky_visibility_comp.h"
#include "sky_visibility_profile_comp.h"
#include "sky_visibility_statistics.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>

namespace ovr::detail {
namespace {
void check(VkResult result) {
  if (result != VK_SUCCESS)
    throw std::runtime_error("Sky visibility Vulkan error " +
                             std::to_string(result));
}
void transition(VkCommandBuffer cmd, VkImage image, VkImageLayout before,
                VkImageLayout after, VkPipelineStageFlags2 source,
                VkAccessFlags2 sourceAccess, VkPipelineStageFlags2 destination,
                VkAccessFlags2 destinationAccess) {
  VkImageMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2};
  barrier.srcStageMask = source;
  barrier.srcAccessMask = sourceAccess;
  barrier.dstStageMask = destination;
  barrier.dstAccessMask = destinationAccess;
  barrier.oldLayout = before;
  barrier.newLayout = after;
  barrier.srcQueueFamilyIndex = barrier.dstQueueFamilyIndex =
      VK_QUEUE_FAMILY_IGNORED;
  barrier.image = image;
  barrier.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.imageMemoryBarrierCount = 1;
  dependency.pImageMemoryBarriers = &barrier;
  vkCmdPipelineBarrier2(cmd, &dependency);
}
} // namespace

SkyVisibility::SkyVisibility(VkPhysicalDevice physical, VkDevice device,
                             VkPipelineCache cache)
    : physical_(physical), device_(device), cache_(cache) {
  const char *profile = std::getenv("OVR_PROFILE_SKY_VISIBILITY");
  profile_ = profile && std::strcmp(profile, "1") == 0;
  try {
    VkImageFormatProperties supported{};
    check(vkGetPhysicalDeviceImageFormatProperties(
        physical_, VK_FORMAT_R32G32B32A32_SFLOAT, VK_IMAGE_TYPE_2D,
        VK_IMAGE_TILING_OPTIMAL,
        VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT, 0,
        &supported));
    const VkDescriptorSetLayoutBinding bindings[]{
        {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1,
         VK_SHADER_STAGE_FRAGMENT_BIT | VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT,
         nullptr},
        {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1,
         VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {3, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1,
         VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {4, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1,
         VK_SHADER_STAGE_COMPUTE_BIT, nullptr}};
    VkDescriptorSetLayoutCreateInfo layout{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    layout.bindingCount = profile_ ? 5 : 4;
    layout.pBindings = bindings;
    check(vkCreateDescriptorSetLayout(device_, &layout, nullptr, &layout_));
    const VkDescriptorPoolSize sizes[]{
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 6},
        {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 3},
        {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 3},
        {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 3}};
    VkDescriptorPoolCreateInfo pool{
        VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets = 3;
    pool.poolSizeCount = profile_ ? 4 : 3;
    pool.pPoolSizes = sizes;
    check(vkCreateDescriptorPool(device_, &pool, nullptr, &pool_));
    VkDescriptorSetAllocateInfo allocate{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocate.descriptorPool = pool_;
    allocate.descriptorSetCount = 1;
    allocate.pSetLayouts = &layout_;
    for (auto &slot : slots_)
      check(vkAllocateDescriptorSets(device_, &allocate, &slot.set));
    VkSamplerCreateInfo sampler{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    sampler.magFilter = sampler.minFilter = VK_FILTER_NEAREST;
    sampler.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    sampler.addressModeU = sampler.addressModeV = sampler.addressModeW =
        VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    check(vkCreateSampler(device_, &sampler, nullptr, &sampler_));
  } catch (...) {
    for (auto &slot : slots_)
      release(slot);
    if (pipeline_)
      vkDestroyPipeline(device_, pipeline_, nullptr);
    if (pipelineLayout_)
      vkDestroyPipelineLayout(device_, pipelineLayout_, nullptr);
    if (sampler_)
      vkDestroySampler(device_, sampler_, nullptr);
    if (pool_)
      vkDestroyDescriptorPool(device_, pool_, nullptr);
    if (layout_)
      vkDestroyDescriptorSetLayout(device_, layout_, nullptr);
    throw;
  }
}
SkyVisibility::~SkyVisibility() {
  for (auto &slot : slots_)
    release(slot);
  if (pipeline_)
    vkDestroyPipeline(device_, pipeline_, nullptr);
  if (pipelineLayout_)
    vkDestroyPipelineLayout(device_, pipelineLayout_, nullptr);
  if (sampler_)
    vkDestroySampler(device_, sampler_, nullptr);
  if (pool_)
    vkDestroyDescriptorPool(device_, pool_, nullptr);
  if (layout_)
    vkDestroyDescriptorSetLayout(device_, layout_, nullptr);
}
void SkyVisibility::release(Slot &slot) {
  if (slot.statisticsMapped)
    vkUnmapMemory(device_, slot.statisticsMemory);
  if (slot.statisticsBuffer)
    vkDestroyBuffer(device_, slot.statisticsBuffer, nullptr);
  if (slot.statisticsMemory)
    vkFreeMemory(device_, slot.statisticsMemory, nullptr);
  if (slot.historyMapped)
    vkUnmapMemory(device_, slot.historyMemory);
  if (slot.historyParameters)
    vkDestroyBuffer(device_, slot.historyParameters, nullptr);
  if (slot.historyMemory)
    vkFreeMemory(device_, slot.historyMemory, nullptr);
  if (slot.view)
    vkDestroyImageView(device_, slot.view, nullptr);
  if (slot.image)
    vkDestroyImage(device_, slot.image, nullptr);
  if (slot.memory)
    vkFreeMemory(device_, slot.memory, nullptr);
  auto set = slot.set;
  slot = {};
  slot.set = set;
}
void SkyVisibility::prepare(unsigned index, uint32_t width, uint32_t height) {
  auto &slot = slots_.at(index);
  if (slot.width == width && slot.height == height)
    return;
  Slot next{};
  next.set = slot.set;
  try {
    VkImageCreateInfo image{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
    image.imageType = VK_IMAGE_TYPE_2D;
    image.format = VK_FORMAT_R32G32B32A32_SFLOAT;
    image.extent = {(width + 1) / 2, (height + 1) / 2, 1};
    image.mipLevels = image.arrayLayers = 1;
    image.samples = VK_SAMPLE_COUNT_1_BIT;
    image.tiling = VK_IMAGE_TILING_OPTIMAL;
    image.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT;
    check(vkCreateImage(device_, &image, nullptr, &next.image));
    VkMemoryRequirements required{};
    vkGetImageMemoryRequirements(device_, next.image, &required);
    VkPhysicalDeviceMemoryProperties memory{};
    vkGetPhysicalDeviceMemoryProperties(physical_, &memory);
    uint32_t type = 0;
    while (type < memory.memoryTypeCount &&
           (!(required.memoryTypeBits & (1u << type)) ||
            !(memory.memoryTypes[type].propertyFlags &
              VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT)))
      ++type;
    if (type == memory.memoryTypeCount)
      throw std::runtime_error("No sky visibility image memory");
    VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    allocation.allocationSize = required.size;
    allocation.memoryTypeIndex = type;
    check(vkAllocateMemory(device_, &allocation, nullptr, &next.memory));
    check(vkBindImageMemory(device_, next.image, next.memory, 0));
    VkImageViewCreateInfo view{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
    view.image = next.image;
    view.viewType = VK_IMAGE_VIEW_TYPE_2D;
    view.format = image.format;
    view.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    check(vkCreateImageView(device_, &view, nullptr, &next.view));
    VkBufferCreateInfo buffer{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    buffer.size = 128;
    buffer.usage = VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT;
    check(vkCreateBuffer(device_, &buffer, nullptr, &next.historyParameters));
    vkGetBufferMemoryRequirements(device_, next.historyParameters, &required);
    uint32_t hostType = 0;
    const auto hostFlags = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                           VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    while (hostType < memory.memoryTypeCount &&
           (!(required.memoryTypeBits & (1u << hostType)) ||
            (memory.memoryTypes[hostType].propertyFlags & hostFlags) != hostFlags))
      ++hostType;
    if (hostType == memory.memoryTypeCount)
      throw std::runtime_error("No sky history uniform memory");
    allocation.allocationSize = required.size;
    allocation.memoryTypeIndex = hostType;
    check(vkAllocateMemory(device_, &allocation, nullptr, &next.historyMemory));
    check(vkBindBufferMemory(device_, next.historyParameters, next.historyMemory, 0));
    check(vkMapMemory(device_, next.historyMemory, 0, buffer.size, 0,
                      &next.historyMapped));
    if (profile_) {
      buffer.size = sizeof(uint32_t) * OVR_SKY_STATISTICS_COUNT;
      buffer.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
      check(vkCreateBuffer(device_, &buffer, nullptr, &next.statisticsBuffer));
      vkGetBufferMemoryRequirements(device_, next.statisticsBuffer, &required);
      hostType = 0;
      while (hostType < memory.memoryTypeCount &&
             (!(required.memoryTypeBits & (1u << hostType)) ||
              (memory.memoryTypes[hostType].propertyFlags & hostFlags) != hostFlags))
        ++hostType;
      if (hostType == memory.memoryTypeCount)
        throw std::runtime_error("No sky statistics host memory");
      allocation.allocationSize = required.size;
      allocation.memoryTypeIndex = hostType;
      check(vkAllocateMemory(device_, &allocation, nullptr, &next.statisticsMemory));
      check(vkBindBufferMemory(device_, next.statisticsBuffer, next.statisticsMemory, 0));
      check(vkMapMemory(device_, next.statisticsMemory, 0, buffer.size, 0,
                        &next.statisticsMapped));
    }
    next.width = width;
    next.height = height;
    // A newer in-flight frame may still sample this slot as its history,
    // even after this slot's own fence has signaled. Retire cross-slot
    // readers before replacing its image during an infrequent resize.
    if (slot.image)
      check(vkDeviceWaitIdle(device_));
  } catch (...) {
    release(next);
    throw;
  }
  release(slot);
  slot = next;
  VkDescriptorImageInfo read{sampler_, slot.view,
                             VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
  VkDescriptorImageInfo write{{}, slot.view, VK_IMAGE_LAYOUT_GENERAL};
  VkWriteDescriptorSet updates[2]{};
  for (unsigned i = 0; i < 2; ++i) {
    updates[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    updates[i].dstSet = slot.set;
    updates[i].dstBinding = i;
    updates[i].descriptorCount = 1;
    updates[i].descriptorType = i ? VK_DESCRIPTOR_TYPE_STORAGE_IMAGE
                                  : VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    updates[i].pImageInfo = i ? &write : &read;
  }
  vkUpdateDescriptorSets(device_, 2, updates, 0, nullptr);
  if (profile_) {
    const VkDescriptorBufferInfo statistics{
        slot.statisticsBuffer, 0, sizeof(uint32_t) * OVR_SKY_STATISTICS_COUNT};
    VkWriteDescriptorSet update{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    update.dstSet = slot.set;
    update.dstBinding = 4;
    update.descriptorCount = 1;
    update.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    update.pBufferInfo = &statistics;
    vkUpdateDescriptorSets(device_, 1, &update, 0, nullptr);
  }
}
void SkyVisibility::record(
    VkCommandBuffer cmd, unsigned index,
    std::span<const VkDescriptorSetLayout, 5> inputLayouts,
    std::span<const VkDescriptorSet, 5> inputs, const float *matrix,
    uint32_t vertexCount, bool splitVertices, uint64_t serial,
    uint64_t sceneRevision, uint64_t changesFromRevision, bool allChanged,
    std::span<const ShadowBounds> changedBounds) {
  if (!pipeline_) {
    std::array<VkDescriptorSetLayout, 6> sets{};
    std::copy(inputLayouts.begin(), inputLayouts.end(), sets.begin());
    sets[5] = layout_;
    VkPushConstantRange push{VK_SHADER_STAGE_COMPUTE_BIT, 0, 80};
    VkPipelineLayoutCreateInfo pipelineLayout{
        VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    pipelineLayout.setLayoutCount = 6;
    pipelineLayout.pSetLayouts = sets.data();
    pipelineLayout.pushConstantRangeCount = 1;
    pipelineLayout.pPushConstantRanges = &push;
    check(vkCreatePipelineLayout(device_, &pipelineLayout, nullptr,
                                 &pipelineLayout_));
    VkShaderModule module{};
    try {
      VkShaderModuleCreateInfo shader{
          VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
      shader.codeSize = profile_ ? sizeof(sky_visibility_profile_comp_spv)
                                : sizeof(sky_visibility_comp_spv);
      shader.pCode = profile_ ? sky_visibility_profile_comp_spv
                             : sky_visibility_comp_spv;
      check(vkCreateShaderModule(device_, &shader, nullptr, &module));
      VkPipelineShaderStageCreateInfo stage{
          VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
      stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
      stage.module = module;
      stage.pName = "main";
      VkComputePipelineCreateInfo compute{
          VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
      compute.stage = stage;
      compute.layout = pipelineLayout_;
      check(vkCreateComputePipelines(device_, cache_, 1, &compute, nullptr,
                                     &pipeline_));
      vkDestroyShaderModule(device_, module, nullptr);
    } catch (...) {
      if (module)
        vkDestroyShaderModule(device_, module, nullptr);
      vkDestroyPipelineLayout(device_, pipelineLayout_, nullptr);
      pipelineLayout_ = {};
      throw;
    }
  }
  auto &slot = slots_.at(index);
  if (profile_) {
    // Slot retirement has completed all prior GPU uses. Queue submission
    // publishes these coherent host writes before the diagnostic dispatch.
    std::memset(slot.statisticsMapped, 0,
                sizeof(uint32_t) * OVR_SKY_STATISTICS_COUNT);
    slot.statisticsSerial = serial;
  }
  const bool previousFrame = previousSerial_ != 0 &&
      serial == previousSerial_ + 1 && previousSlot_ != index &&
      slots_[previousSlot_].width == slot.width &&
      slots_[previousSlot_].height == slot.height;
  const bool sameCamera = previousFrame &&
      std::memcmp(previousCamera_.data(), matrix, sizeof(float) * 16) == 0;
  const bool unchanged = previousFrame && sceneRevision == previousSceneRevision_;
  const bool partial = previousFrame && !unchanged && !allChanged &&
      changesFromRevision == previousSceneRevision_ && !changedBounds.empty();
  ShadowBounds changed;
  if (partial)
    for (const auto &bounds : changedBounds) {
      if (!bounds.valid()) {
        changed = {};
        break;
      }
      changed.add(bounds.lo);
      changed.add(bounds.hi);
    }
  struct alignas(16) HistoryParameters {
    float camera[16];
    float lower[4];
    float upper[4];
    uint32_t state[4];
  } parameters{};
  static_assert(sizeof(parameters) == 112);
  std::memcpy(parameters.camera, previousCamera_.data(), sizeof(parameters.camera));
  bool finiteChanged = changed.valid();
  if (finiteChanged)
    for (unsigned axis = 0; axis < 3; ++axis) {
      parameters.lower[axis] = float(changed.lo[axis]);
      parameters.upper[axis] = float(changed.hi[axis]);
      finiteChanged &= std::isfinite(parameters.lower[axis]) &&
                       std::isfinite(parameters.upper[axis]);
    }
  parameters.state[0] = unchanged || (partial && finiteChanged);
  parameters.state[1] = partial && finiteChanged;
  parameters.state[2] = uint32_t(serial);
  // A stable scene first starts a new estimate, then accumulates 392 sky
  // connections before reuse. A camera or caster edit immediately returns to
  // the existing reprojected/fresh path; the first subsequent stable frame
  // seeds a new estimate instead of preserving stale dynamic visibility.
  steadyFrames_ = sameCamera && unchanged
      ? std::min(steadyFrames_ + 1u, 96u) : 0u;
  parameters.state[3] = steadyFrames_;
  std::memcpy(slot.historyMapped, &parameters, sizeof(parameters));
  const VkDescriptorImageInfo previousImage{
      sampler_, previousFrame ? slots_[previousSlot_].view : slot.view,
      previousFrame ? VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL
                    : VK_IMAGE_LAYOUT_GENERAL};
  const VkDescriptorBufferInfo historyBuffer{slot.historyParameters, 0,
                                             sizeof(parameters)};
  VkWriteDescriptorSet historyWrites[2]{};
  historyWrites[0] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
  historyWrites[0].dstSet = slot.set;
  historyWrites[0].dstBinding = 2;
  historyWrites[0].descriptorCount = 1;
  historyWrites[0].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
  historyWrites[0].pImageInfo = &previousImage;
  historyWrites[1] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
  historyWrites[1].dstSet = slot.set;
  historyWrites[1].dstBinding = 3;
  historyWrites[1].descriptorCount = 1;
  historyWrites[1].descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
  historyWrites[1].pBufferInfo = &historyBuffer;
  vkUpdateDescriptorSets(device_, 2, historyWrites, 0, nullptr);
  transition(cmd, slot.image, VK_IMAGE_LAYOUT_UNDEFINED,
             VK_IMAGE_LAYOUT_GENERAL, VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                 VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
             VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
             VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
             VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline_);
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipelineLayout_,
                          0, 5, inputs.data(), 0, nullptr);
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipelineLayout_,
                          5, 1, &slot.set, 0, nullptr);
  vkCmdPushConstants(cmd, pipelineLayout_, VK_SHADER_STAGE_COMPUTE_BIT, 0, 64,
                     matrix);
  const uint32_t geometry[]{0, vertexCount, uint32_t(splitVertices), 0};
  vkCmdPushConstants(cmd, pipelineLayout_, VK_SHADER_STAGE_COMPUTE_BIT, 64, 16,
                     geometry);
  // Sky output is half resolution. Fresh work compacts rays from 8x4 receivers;
  // settled history copies an 8x8 output tile with all lanes active.
  if (steadyFrames_ == 96u)
    vkCmdDispatch(cmd, (slot.width + 15) / 16, (slot.height + 15) / 16, 1);
  else
    vkCmdDispatch(cmd, (slot.width + 15) / 16, (slot.height + 7) / 8, 1);
  if (profile_) {
    VkMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
    barrier.srcStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
    barrier.srcAccessMask = VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
    barrier.dstStageMask = VK_PIPELINE_STAGE_2_HOST_BIT;
    barrier.dstAccessMask = VK_ACCESS_2_HOST_READ_BIT;
    VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
    dependency.memoryBarrierCount = 1;
    dependency.pMemoryBarriers = &barrier;
    vkCmdPipelineBarrier2(cmd, &dependency);
  }
  transition(cmd, slot.image, VK_IMAGE_LAYOUT_GENERAL,
             VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
             VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
             VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
             VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                 VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
             VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
  std::memcpy(previousCamera_.data(), matrix, sizeof(parameters.camera));
  previousSerial_ = serial;
  previousSceneRevision_ = sceneRevision;
  previousSlot_ = index;
}

void SkyVisibility::report(unsigned index, uint64_t serial) const {
  if (!profile_)
    return;
  const auto &slot = slots_.at(index);
  if (slot.statisticsSerial != serial || !slot.statisticsMapped)
    return;
  const auto *counts = static_cast<const uint32_t *>(slot.statisticsMapped);
  std::fprintf(stderr,
      "OVRSKY serial=%llu width=%u height=%u background=%u settled=%u "
      "reused-caster=%u reused-camera=%u miss-no-history=%u miss-reseed=%u "
      "miss-reproject=%u fresh-changed=%u fresh-matched=%u rays=%u\n",
      static_cast<unsigned long long>(serial), (slot.width + 1) / 2,
      (slot.height + 1) / 2, counts[OVR_SKY_BACKGROUND], counts[OVR_SKY_SETTLED],
      counts[OVR_SKY_REUSED_CASTER], counts[OVR_SKY_REUSED_CAMERA],
      counts[OVR_SKY_MISS_NO_HISTORY], counts[OVR_SKY_MISS_RESEED],
      counts[OVR_SKY_MISS_REPROJECT], counts[OVR_SKY_FRESH_CHANGED],
      counts[OVR_SKY_FRESH_MATCHED], counts[OVR_SKY_RAYS]);
}
} // namespace ovr::detail
