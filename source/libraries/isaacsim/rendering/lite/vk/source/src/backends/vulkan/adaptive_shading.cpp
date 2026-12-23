// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "adaptive_shading.h"
#include "adaptive_resolve_comp.h"
#include "adaptive_resolve_comp_hdr.h"
#include "adaptive_resolve_probes_comp.h"
#include "adaptive_resolve_probes_comp_hdr.h"
#include "adaptive_resolve_radiance_comp.h"
#include "adaptive_resolve_radiance_comp_hdr.h"
#include "adaptive_shading_comp.h"
#include "adaptive_shading_dispatch_comp.h"
#include "pipeline_statistics.h"
#include "shader_material_variants.h"
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace ovr::detail {
namespace {
void check(VkResult result) {
  if (result != VK_SUCCESS)
    throw std::runtime_error("Adaptive shading Vulkan error " +
                             std::to_string(result));
}
constexpr VkDeviceSize counterBytes = 16 * sizeof(uint32_t);
void memoryBarrier(VkCommandBuffer command, VkPipelineStageFlags2 source,
                   VkAccessFlags2 sourceAccess,
                   VkPipelineStageFlags2 destination,
                   VkAccessFlags2 destinationAccess) {
  VkMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  barrier.srcStageMask = source;
  barrier.srcAccessMask = sourceAccess;
  barrier.dstStageMask = destination;
  barrier.dstAccessMask = destinationAccess;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.memoryBarrierCount = 1;
  dependency.pMemoryBarriers = &barrier;
  vkCmdPipelineBarrier2(command, &dependency);
}
void imageBarrier(VkCommandBuffer command, VkImage image,
                  VkImageLayout oldLayout, VkImageLayout newLayout,
                  VkPipelineStageFlags2 source, VkAccessFlags2 sourceAccess,
                  VkPipelineStageFlags2 destination,
                  VkAccessFlags2 destinationAccess) {
  VkImageMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2};
  barrier.image = image;
  barrier.oldLayout = oldLayout;
  barrier.newLayout = newLayout;
  barrier.srcStageMask = source;
  barrier.srcAccessMask = sourceAccess;
  barrier.dstStageMask = destination;
  barrier.dstAccessMask = destinationAccess;
  barrier.srcQueueFamilyIndex = barrier.dstQueueFamilyIndex =
      VK_QUEUE_FAMILY_IGNORED;
  barrier.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.imageMemoryBarrierCount = 1;
  dependency.pImageMemoryBarriers = &barrier;
  vkCmdPipelineBarrier2(command, &dependency);
}
} // namespace
AdaptiveShading::AdaptiveShading(
    VkPhysicalDevice physical, VkDevice device,
    std::span<const VkDescriptorSetLayout> sceneLayouts,
    unsigned environmentFlavor, bool profile, bool areaPcf, bool multiview,
    bool statistics, unsigned areaLobes, bool linearColor)
    : physical_(physical), device_(device),
      environmentFlavor_(environmentFlavor), areaLobes_(areaLobes),
      profile_(profile), areaPcf_(areaPcf), multiview_(multiview),
      statistics_(statistics), linearColor_(linearColor) {
  try {
    if (sceneLayouts.size() != 5 || environmentFlavor > 2 || areaLobes > 7)
      throw std::invalid_argument("Invalid adaptive shading layouts");
    VkPhysicalDeviceProperties properties;
    vkGetPhysicalDeviceProperties(physical_, &properties);
    maximumStorageRange_ = properties.limits.maxStorageBufferRange;
    VkDescriptorSetLayoutBinding bindings[]{
        {0, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT,
         nullptr},
        {1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT,
         nullptr},
        {2, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT,
         nullptr},
        {3, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT,
         nullptr},
        {4, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT,
         nullptr}};
    VkDescriptorSetLayoutCreateInfo descriptor{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    descriptor.bindingCount = linearColor_ ? 5 : 4;
    descriptor.pBindings = bindings;
    check(vkCreateDescriptorSetLayout(device_, &descriptor, nullptr,
                                      &descriptorLayout_));
    VkDescriptorPoolSize sizes[]{
        {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, linearColor_ ? 6u : 3u},
        {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 9}};
    VkDescriptorPoolCreateInfo pool{
        VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets = 3;
    pool.poolSizeCount = 2;
    pool.pPoolSizes = sizes;
    check(vkCreateDescriptorPool(device_, &pool, nullptr, &pool_));
    VkDescriptorSetAllocateInfo allocate{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocate.descriptorPool = pool_;
    allocate.descriptorSetCount = 1;
    allocate.pSetLayouts = &descriptorLayout_;
    for (auto &slot : slots_)
      check(vkAllocateDescriptorSets(device_, &allocate, &slot.set));
    std::vector<VkDescriptorSetLayout> layouts(sceneLayouts.begin(),
                                               sceneLayouts.end());
    layouts.push_back(descriptorLayout_);
    const VkPushConstantRange push{VK_SHADER_STAGE_COMPUTE_BIT, 0, 80};
    VkPipelineLayoutCreateInfo layout{
        VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    layout.setLayoutCount = uint32_t(layouts.size());
    layout.pSetLayouts = layouts.data();
    layout.pushConstantRangeCount = 1;
    layout.pPushConstantRanges = &push;
    check(vkCreatePipelineLayout(device_, &layout, nullptr, &layout_));
    std::array<VkBool32, 18> flags{};
    flags[16] = profile_;
    classify_ = pipeline(adaptive_shading_comp_spv, flags, "adaptive-classify");
    dispatch_ =
        pipeline(adaptive_shading_dispatch_comp_spv, {}, "adaptive-dispatch");
  } catch (...) {
    destroy();
    throw;
  }
}
VkPipeline AdaptiveShading::pipeline(std::span<const uint32_t> code,
                                     std::span<const VkBool32> flags,
                                     const char *role, bool commonMaterials) {
  if (commonMaterials)
    code = commonMaterialShader(code);
  VkShaderModule module{};
  VkPipeline result{};
  try {
    VkShaderModuleCreateInfo shader{
        VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    shader.codeSize = code.size_bytes();
    shader.pCode = code.data();
    check(vkCreateShaderModule(device_, &shader, nullptr, &module));
    std::vector<VkSpecializationMapEntry> entries;
    for (uint32_t i = 0; i < flags.size(); ++i)
      entries.push_back({i, i * uint32_t(sizeof(VkBool32)), sizeof(VkBool32)});
    entries.push_back({73, uint32_t(flags.size_bytes()), sizeof(VkBool32)});
    std::vector<VkBool32> values(flags.begin(), flags.end());
    values.push_back(commonMaterials);
    VkSpecializationInfo specialization{
        uint32_t(entries.size()), entries.data(),
        values.size() * sizeof(VkBool32), values.data()};
    VkComputePipelineCreateInfo create{
        VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    create.layout = layout_;
    create.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    if (statistics_)
      create.flags = VK_PIPELINE_CREATE_CAPTURE_STATISTICS_BIT_KHR;
    create.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    create.stage.module = module;
    create.stage.pName = "main";
    create.stage.pSpecializationInfo = &specialization;
    check(vkCreateComputePipelines(device_, VK_NULL_HANDLE, 1, &create, nullptr,
                                   &result));
    if (statistics_)
      printPipelineStatistics(device_, result, role,
                              flags.size() > 1 && flags[1],
                              flags.size() > 2 && flags[2], false);
    vkDestroyShaderModule(device_, module, nullptr);
    return result;
  } catch (...) {
    if (module)
      vkDestroyShaderModule(device_, module, nullptr);
    throw;
  }
}
uint32_t AdaptiveShading::memoryType(uint32_t bits,
                                     VkMemoryPropertyFlags flags) const {
  VkPhysicalDeviceMemoryProperties properties;
  vkGetPhysicalDeviceMemoryProperties(physical_, &properties);
  for (uint32_t i = 0; i < properties.memoryTypeCount; ++i)
    if ((bits & (1u << i)) &&
        (properties.memoryTypes[i].propertyFlags & flags) == flags)
      return i;
  throw std::runtime_error("No adaptive shading memory type");
}
AdaptiveShading::Buffer AdaptiveShading::buffer(VkDeviceSize size,
                                                VkBufferUsageFlags usage,
                                                bool host) const {
  Buffer result;
  try {
    VkBufferCreateInfo create{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    create.size = size;
    create.usage = usage;
    check(vkCreateBuffer(device_, &create, nullptr, &result.handle));
    VkMemoryRequirements requirements;
    vkGetBufferMemoryRequirements(device_, result.handle, &requirements);
    VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    allocation.allocationSize = requirements.size;
    allocation.memoryTypeIndex =
        memoryType(requirements.memoryTypeBits,
                   host ? VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                              VK_MEMORY_PROPERTY_HOST_COHERENT_BIT
                        : VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    check(vkAllocateMemory(device_, &allocation, nullptr, &result.memory));
    check(vkBindBufferMemory(device_, result.handle, result.memory, 0));
    if (host)
      check(vkMapMemory(device_, result.memory, 0, VK_WHOLE_SIZE, 0,
                        &result.mapped));
    return result;
  } catch (...) {
    if (result.handle)
      vkDestroyBuffer(device_, result.handle, nullptr);
    if (result.memory)
      vkFreeMemory(device_, result.memory, nullptr);
    throw;
  }
}
void AdaptiveShading::release(Slot &slot) {
  for (auto b : {slot.counters, slot.readback, slot.work, slot.dispatch}) {
    if (b.mapped)
      vkUnmapMemory(device_, b.memory);
    if (b.handle)
      vkDestroyBuffer(device_, b.handle, nullptr);
    if (b.memory)
      vkFreeMemory(device_, b.memory, nullptr);
  }
  const auto set = slot.set;
  slot = {};
  slot.set = set;
}
void AdaptiveShading::destroy() {
  for (auto &slot : slots_)
    release(slot);
  for (auto &mode : shaders_)
    for (auto pair : mode)
      for (auto shader : pair)
        if (shader)
          vkDestroyPipeline(device_, shader, nullptr);
  for (auto shader : {classify_, dispatch_})
    if (shader)
      vkDestroyPipeline(device_, shader, nullptr);
  if (layout_)
    vkDestroyPipelineLayout(device_, layout_, nullptr);
  if (pool_)
    vkDestroyDescriptorPool(device_, pool_, nullptr);
  if (descriptorLayout_)
    vkDestroyDescriptorSetLayout(device_, descriptorLayout_, nullptr);
}
AdaptiveShading::~AdaptiveShading() { destroy(); }
void AdaptiveShading::prepare(unsigned index, uint32_t width, uint32_t height,
                              VkImageView color, unsigned variant,
                              VkImageView linearColor, bool commonMaterials) {
  if (linearColor_ != bool(linearColor))
    throw std::invalid_argument(
        "Adaptive shading linear color attachment mismatch");
  auto &slot = slots_.at(index);
  slot.commonMaterials = commonMaterials;
  auto &shaders = shaders_[commonMaterials].at(variant);
  for (unsigned coarse = 0; coarse < 2; ++coarse)
    if (!shaders[coarse]) {
      std::array<VkBool32, 19> flags{};
      flags[0] = VK_TRUE;
      flags[1] = variant & 1u;
      flags[2] = (variant >> 1u) & 1u;
      flags[3] = (variant >> 2u) & 1u;
      flags[4] = multiview_;
      flags[5] = (variant >> 3u) & 1u;
      flags[6] = (variant >> 4u) & 1u;
      flags[8] = 7;
      flags[14] = areaPcf_;
      flags[16] = profile_;
      flags[17] = coarse;
      flags[18] = areaLobes_;
      std::span<const uint32_t> code =
          environmentFlavor_ == 2
              ? std::span<const uint32_t>(adaptive_resolve_radiance_comp_spv)
          : environmentFlavor_ == 1
              ? std::span<const uint32_t>(adaptive_resolve_probes_comp_spv)
              : std::span<const uint32_t>(adaptive_resolve_comp_spv);
      if (linearColor_)
        code = environmentFlavor_ == 2
                   ? std::span<const uint32_t>(
                         adaptive_resolve_radiance_comp_hdr_spv)
               : environmentFlavor_ == 1
                   ? std::span<const uint32_t>(
                         adaptive_resolve_probes_comp_hdr_spv)
                   : std::span<const uint32_t>(adaptive_resolve_comp_hdr_spv);
      shaders[coarse] =
          pipeline(code, flags, coarse ? "adaptive-coarse" : "adaptive-fine",
                   commonMaterials);
    }
  if (slot.width == width && slot.height == height && slot.color == color &&
      slot.linearColor == linearColor)
    return;
  Slot next;
  next.commonMaterials = commonMaterials;
  next.set = slot.set;
  try {
    const uint64_t pixels = uint64_t(width) * height,
                   quads = uint64_t((width + 1) / 2) * ((height + 1) / 2);
    if (!width || !height ||
        pixels + quads > std::numeric_limits<uint32_t>::max())
      throw std::length_error("Adaptive shading extent overflow");
    if ((pixels + quads) * sizeof(uint32_t) > maximumStorageRange_)
      throw std::length_error(
          "Adaptive shading work exceeds device storage range");
    next.width = width;
    next.height = height;
    next.color = color;
    next.linearColor = linearColor;
    next.counters = buffer(counterBytes,
                           VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
                               VK_BUFFER_USAGE_TRANSFER_DST_BIT |
                               VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                           false);
    if (profile_)
      next.readback =
          buffer(counterBytes, VK_BUFFER_USAGE_TRANSFER_DST_BIT, true);
    next.work = buffer((pixels + quads) * sizeof(uint32_t),
                       VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, false);
    next.dispatch = buffer(6 * sizeof(uint32_t),
                           VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
                               VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT,
                           false);
    VkDescriptorImageInfo image{VK_NULL_HANDLE, color, VK_IMAGE_LAYOUT_GENERAL};
    VkDescriptorBufferInfo buffers[]{{next.counters.handle, 0, counterBytes},
                                     {next.work.handle, 0, VK_WHOLE_SIZE},
                                     {next.dispatch.handle, 0, VK_WHOLE_SIZE}};
    VkDescriptorImageInfo linearImage{VK_NULL_HANDLE, linearColor,
                                      VK_IMAGE_LAYOUT_GENERAL};
    VkWriteDescriptorSet writes[5]{};
    for (unsigned i = 0; i < 4; ++i) {
      writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
      writes[i].dstSet = next.set;
      writes[i].dstBinding = i;
      writes[i].descriptorCount = 1;
      writes[i].descriptorType = i ? VK_DESCRIPTOR_TYPE_STORAGE_BUFFER
                                   : VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
      if (i)
        writes[i].pBufferInfo = &buffers[i - 1];
      else
        writes[i].pImageInfo = &image;
    }
    if (linearColor_) {
      writes[4] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
      writes[4].dstSet = next.set;
      writes[4].dstBinding = 4;
      writes[4].descriptorCount = 1;
      writes[4].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
      writes[4].pImageInfo = &linearImage;
    }
    vkUpdateDescriptorSets(device_, linearColor_ ? 5 : 4, writes, 0, nullptr);
    release(slot);
    slot = next;
  } catch (...) {
    release(next);
    throw;
  }
}
void AdaptiveShading::record(
    VkCommandBuffer command, unsigned index, VkImage color,
    std::array<VkDescriptorSet, 3> scene, VkDescriptorSet surfaces,
    std::span<const float, 16> matrix, uint32_t vertexCount, bool splitVertices,
    uint32_t shadowCount, bool forceFine, float shadowThreshold,
    unsigned variant, VkImage linearColor) {
  auto &slot = slots_.at(index);
  memoryBarrier(
      command, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
      VK_ACCESS_2_MEMORY_WRITE_BIT,
      VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_2_CLEAR_BIT,
      VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
          VK_ACCESS_2_SHADER_SAMPLED_READ_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT);
  imageBarrier(command, color, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
               VK_IMAGE_LAYOUT_GENERAL,
               VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
               VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
               VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
               VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
  if (linearColor_)
    imageBarrier(command, linearColor, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                 VK_IMAGE_LAYOUT_GENERAL,
                 VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
                 VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
                 VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                 VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
  // The caller's ordinary rendering clear already supplied the background.
  // Its data remains intact where the visibility image has no surface.
  vkCmdFillBuffer(command, slot.counters.handle, 0, counterBytes, 0);
  memoryBarrier(command, VK_PIPELINE_STAGE_2_CLEAR_BIT,
                VK_ACCESS_2_TRANSFER_WRITE_BIT,
                VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                    VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
  vkCmdBindDescriptorSets(command, VK_PIPELINE_BIND_POINT_COMPUTE, layout_, 0,
                          3, scene.data(), 0, nullptr);
  vkCmdBindDescriptorSets(command, VK_PIPELINE_BIND_POINT_COMPUTE, layout_, 4,
                          1, &surfaces, 0, nullptr);
  vkCmdBindDescriptorSets(command, VK_PIPELINE_BIND_POINT_COMPUTE, layout_, 5,
                          1, &slot.set, 0, nullptr);
  struct {
    uint32_t shadowCount, forceFine;
    float threshold;
  } parameters{shadowCount, uint32_t(forceFine), shadowThreshold};
  vkCmdPushConstants(command, layout_, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                     sizeof(parameters), &parameters);
  vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_COMPUTE, classify_);
  const uint32_t groups =
      (((slot.width + 1) / 2) * ((slot.height + 1) / 2) + 63) / 64;
  const uint32_t x = std::min(groups, 4096u);
  vkCmdDispatch(command, x, (groups + x - 1) / x, 1);
  memoryBarrier(command, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                    VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
  vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_COMPUTE, dispatch_);
  vkCmdDispatch(command, 1, 1, 1);
  memoryBarrier(command, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT |
                    VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT |
                    VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                    VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
  vkCmdPushConstants(command, layout_, VK_SHADER_STAGE_COMPUTE_BIT, 0, 64,
                     matrix.data());
  const uint32_t geometry[]{0, vertexCount, uint32_t(splitVertices), 1};
  vkCmdPushConstants(command, layout_, VK_SHADER_STAGE_COMPUTE_BIT, 64,
                     sizeof(geometry), geometry);
  for (unsigned coarse = 0; coarse < 2; ++coarse) {
    vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_COMPUTE,
                      shaders_[slot.commonMaterials][variant][coarse]);
    vkCmdDispatchIndirect(command, slot.dispatch.handle,
                          coarse ? 0 : 3 * sizeof(uint32_t));
  }
  imageBarrier(command, color, VK_IMAGE_LAYOUT_GENERAL,
               VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
               VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
               VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
               VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
               VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT |
                   VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
  if (linearColor_)
    imageBarrier(command, linearColor, VK_IMAGE_LAYOUT_GENERAL,
                 VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                 VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                 VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                 VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
                 VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT |
                     VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
  if (profile_) {
    memoryBarrier(command, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                  VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                  VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT);
    const VkBufferCopy copy{0, 0, counterBytes};
    vkCmdCopyBuffer(command, slot.counters.handle, slot.readback.handle, 1,
                    &copy);
    memoryBarrier(command, VK_PIPELINE_STAGE_2_COPY_BIT,
                  VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_HOST_BIT,
                  VK_ACCESS_2_HOST_READ_BIT);
  }
}
void AdaptiveShading::report(unsigned index, uint64_t serial) const {
  if (!profile_)
    return;
  const auto *counts =
      static_cast<const uint32_t *>(slots_.at(index).readback.mapped);
  std::fprintf(stderr,
               "OVRADAPTIVESHADING serial=%llu coarse_work=%u fine_work=%u "
               "visible_pixels=%u coarse_visible_pixels=%u identity_rejects=%u "
               "material_rejects=%u shadow_rejects=%u coarse_evaluations=%u "
               "fine_evaluations=%u\n",
               static_cast<unsigned long long>(serial), counts[0], counts[1],
               counts[2], counts[3], counts[4], counts[5], counts[6], counts[7],
               counts[8]);
}
} // namespace ovr::detail
