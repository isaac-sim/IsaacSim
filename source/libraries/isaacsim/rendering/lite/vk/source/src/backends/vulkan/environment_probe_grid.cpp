// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "environment_probe_grid.h"
#include "environment_probe_prepare_comp.h"
#include "environment_probe_incremental_comp.h"
#include "../../shaders/environment_sampling_layout.h"
#include <ovr/detail/environment_probe_layout.h>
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
    throw std::runtime_error("Environment probe Vulkan error " + std::to_string(result));
}
constexpr VkFormat format = VK_FORMAT_R16G16B16A16_SFLOAT;
constexpr auto shaders = VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                         VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
static_assert(96 + OVR_ENVIRONMENT_PROBE_SOURCES * OVR_ENVIRONMENT_IMPORTANCE_SAMPLES <= 128);
} // namespace

EnvironmentProbeGrid::EnvironmentProbeGrid(VkPhysicalDevice physical,
                                         VkDevice device, unsigned axis, bool selective,
                                         bool diffuse)
    : physical_(physical), device_(device), selective_(selective), diffuse_(diffuse) {
  if (axis != 32 && axis != 64)
    throw std::invalid_argument("Environment probe axis must be 32 or 64");
  axis_ = axis;
  const char *incremental = std::getenv("OVR_ENVIRONMENT_PROBE_INCREMENTAL");
  if (incremental && std::strcmp(incremental, "0") && std::strcmp(incremental, "1"))
    throw std::invalid_argument("OVR_ENVIRONMENT_PROBE_INCREMENTAL must be 0 or 1");
  incremental_ = !incremental || !std::strcmp(incremental, "1");
  // Counter copies have a different cost from timestamp-only profiling.
  const char *profile = std::getenv("OVR_PROFILE_ENVIRONMENT_PROBES");
  profile_ = incremental_ && profile && std::strcmp(profile, "0");
  const uint32_t depth = (axis + OVR_ENVIRONMENT_PROBE_GUARDS) *
                        OVR_ENVIRONMENT_PROBE_COEFFICIENTS * OVR_ENVIRONMENT_PROBE_SOURCES;
  try {
    VkFormatProperties properties;
    vkGetPhysicalDeviceFormatProperties(physical, format, &properties);
    constexpr auto required = VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT |
                              VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT |
                              VK_FORMAT_FEATURE_STORAGE_IMAGE_BIT;
    if ((properties.optimalTilingFeatures & required) != required)
      throw std::runtime_error("Environment probes require filterable RGBA16F storage images");
    VkImageFormatProperties imageProperties;
    check(vkGetPhysicalDeviceImageFormatProperties(physical, format,
        VK_IMAGE_TYPE_3D, VK_IMAGE_TILING_OPTIMAL,
        VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT, 0, &imageProperties));
    if (axis > imageProperties.maxExtent.width || axis > imageProperties.maxExtent.height ||
        depth > imageProperties.maxExtent.depth)
      throw std::runtime_error("Environment probe atlas exceeds 3D image limits");
    VkImageCreateInfo create{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
    create.imageType = VK_IMAGE_TYPE_3D;
    create.format = format;
    create.extent = {axis, axis, depth};
    create.mipLevels = create.arrayLayers = 1;
    create.samples = VK_SAMPLE_COUNT_1_BIT;
    create.tiling = VK_IMAGE_TILING_OPTIMAL;
    create.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT;
    check(vkCreateImage(device_, &create, nullptr, &image_));
    VkMemoryRequirements requirements;
    vkGetImageMemoryRequirements(device_, image_, &requirements);
    bytes_ = requirements.size;
    VkPhysicalDeviceMemoryProperties memory;
    vkGetPhysicalDeviceMemoryProperties(physical, &memory);
    unsigned type = 0;
    while (type < memory.memoryTypeCount &&
           (!(requirements.memoryTypeBits & (1u << type)) ||
            !(memory.memoryTypes[type].propertyFlags & VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT)))
      ++type;
    if (type == memory.memoryTypeCount)
      throw std::runtime_error("No environment probe image memory type");
    VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    allocation.allocationSize = requirements.size;
    allocation.memoryTypeIndex = type;
    check(vkAllocateMemory(device_, &allocation, nullptr, &memory_));
    check(vkBindImageMemory(device_, image_, memory_, 0));
    VkImageViewCreateInfo view{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
    view.image = image_;
    view.viewType = VK_IMAGE_VIEW_TYPE_3D;
    view.format = format;
    view.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    check(vkCreateImageView(device_, &view, nullptr, &view_));
    VkSamplerCreateInfo sampler{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    sampler.magFilter = sampler.minFilter = VK_FILTER_LINEAR;
    sampler.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    sampler.addressModeU = sampler.addressModeV = sampler.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    check(vkCreateSampler(device_, &sampler, nullptr, &sampler_));
    const VkDeviceSize stateBytes = incremental_ ? 16 + VkDeviceSize(axis) * axis * axis * 16 : 16;
    VkPhysicalDeviceProperties limits;
    vkGetPhysicalDeviceProperties(physical_, &limits);
    if (limits.limits.maxStorageBufferRange < stateBytes)
      throw std::runtime_error("Environment probe state exceeds device storage range");
    state_ = allocate(stateBytes, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
        VK_BUFFER_USAGE_TRANSFER_DST_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT);
    bytes_ += state_.bytes;
    if (profile_)
      for (auto &buffer : readback_) {
        buffer = allocate(16, VK_BUFFER_USAGE_TRANSFER_DST_BIT, true);
        bytes_ += buffer.bytes;
      }
  } catch (...) { destroy(); throw; }
}

EnvironmentProbeGrid::Buffer EnvironmentProbeGrid::allocate(VkDeviceSize bytes,
                                                          VkBufferUsageFlags usage, bool mapped) {
  Buffer result;
  try {
    VkBufferCreateInfo buffer{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    buffer.size = bytes; buffer.usage = usage;
    check(vkCreateBuffer(device_, &buffer, nullptr, &result.handle));
    VkMemoryRequirements requirements;
    vkGetBufferMemoryRequirements(device_, result.handle, &requirements);
    VkPhysicalDeviceMemoryProperties memory;
    vkGetPhysicalDeviceMemoryProperties(physical_, &memory);
    const VkMemoryPropertyFlags flags = mapped ? VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT
                                               : VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT;
    uint32_t type = UINT32_MAX;
    for (uint32_t i = 0; i < memory.memoryTypeCount; ++i)
      if ((requirements.memoryTypeBits & (1u << i)) &&
          (memory.memoryTypes[i].propertyFlags & flags) == flags) { type = i; break; }
    if (type == UINT32_MAX)throw std::runtime_error("No environment probe state memory");
    VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    allocation.allocationSize = requirements.size; allocation.memoryTypeIndex = type;
    check(vkAllocateMemory(device_, &allocation, nullptr, &result.memory));
    check(vkBindBufferMemory(device_, result.handle, result.memory, 0));
    result.bytes = requirements.size;
    if (mapped)check(vkMapMemory(device_, result.memory, 0, bytes, 0, &result.mapped));
  } catch (...) { release(result); throw; }
  return result;
}
void EnvironmentProbeGrid::release(Buffer &buffer) {
  if (buffer.mapped)vkUnmapMemory(device_, buffer.memory);
  if (buffer.handle)vkDestroyBuffer(device_, buffer.handle, nullptr);
  if (buffer.memory)vkFreeMemory(device_, buffer.memory, nullptr);
  buffer = {};
}
void EnvironmentProbeGrid::destroy() {
  for (auto &buffer : readback_)release(buffer);
  release(state_);
  if (pipeline_)vkDestroyPipeline(device_, pipeline_, nullptr);
  if (sampler_)vkDestroySampler(device_, sampler_, nullptr);
  if (view_)vkDestroyImageView(device_, view_, nullptr);
  if (image_)vkDestroyImage(device_, image_, nullptr);
  if (memory_)vkFreeMemory(device_, memory_, nullptr);
}
EnvironmentProbeGrid::~EnvironmentProbeGrid() { destroy(); }
VkDescriptorImageInfo EnvironmentProbeGrid::sampled() const {
  return {sampler_, view_, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
}
VkDescriptorImageInfo EnvironmentProbeGrid::storage() const {
  return {VK_NULL_HANDLE, view_, VK_IMAGE_LAYOUT_GENERAL};
}
void EnvironmentProbeGrid::transition(VkCommandBuffer command, VkImageLayout oldLayout,
                                     VkImageLayout newLayout, VkPipelineStageFlags2 source,
                                     VkAccessFlags2 sourceAccess, VkPipelineStageFlags2 destination,
                                     VkAccessFlags2 destinationAccess) {
  VkImageMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2};
  barrier.srcStageMask = source; barrier.srcAccessMask = sourceAccess;
  barrier.dstStageMask = destination; barrier.dstAccessMask = destinationAccess;
  barrier.oldLayout = oldLayout; barrier.newLayout = newLayout;
  barrier.srcQueueFamilyIndex = barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
  barrier.image = image_;
  barrier.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
  VkBufferMemoryBarrier2 state{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2};
  // Include prior mask readers/writers in the existing transition, preserving
  // queue ordering without an extra submission or normal counter readback.
  const bool update = incremental_ && oldLayout == VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
  if (update) {
    state.srcStageMask = state.dstStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
    state.srcAccessMask = state.dstAccessMask = VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_SHADER_WRITE_BIT;
    if (profile_) {
      state.srcStageMask |= VK_PIPELINE_STAGE_2_TRANSFER_BIT;
      state.srcAccessMask |= VK_ACCESS_2_TRANSFER_READ_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT;
      state.dstStageMask |= VK_PIPELINE_STAGE_2_TRANSFER_BIT;
      state.dstAccessMask |= VK_ACCESS_2_TRANSFER_WRITE_BIT;
    }
    state.srcQueueFamilyIndex = state.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    state.buffer = state_.handle; state.size = VK_WHOLE_SIZE;
  }
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.imageMemoryBarrierCount = 1; dependency.pImageMemoryBarriers = &barrier;
  dependency.bufferMemoryBarrierCount = update; dependency.pBufferMemoryBarriers = &state;
  vkCmdPipelineBarrier2(command, &dependency);
}
void EnvironmentProbeGrid::initialize(VkCommandBuffer command) {
  transition(command, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
             VK_PIPELINE_STAGE_2_NONE, 0, shaders, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
}
bool EnvironmentProbeGrid::compatible(const Lighting &lighting) const {
  return ready_ && lighting.environmentControl == lighting_.environmentControl &&
         lighting.environmentRotation == lighting_.environmentRotation &&
         lighting.environmentDiffuseRadiance == lighting_.environmentDiffuseRadiance;
}
std::array<uint32_t, 4> EnvironmentProbeGrid::countsFor(const std::array<float, 4> &spacing) const {
  for (unsigned i = 0; i < 3; ++i)
    if (!std::isfinite(spacing[i]) || spacing[i] <= 0)
      throw std::invalid_argument("Environment probe bounds require positive finite extent");
  const float maximum = std::max({spacing[0], spacing[1], spacing[2]});
  std::array<uint32_t, 4> counts{0, 0, 0, axis_};
  for (unsigned i = 0; i < 3; ++i)
    counts[i] = std::clamp(uint32_t(std::ceil(1 + (axis_ - 1) * double(spacing[i]) / maximum)), 4u, axis_);
  return counts;
}
void EnvironmentProbeGrid::record(VkCommandBuffer command, VkPipelineLayout layout,
                                  const std::array<VkDescriptorSet, 3> &inputs,
                                  const std::array<uint32_t, 4> &counts, bool full, unsigned slot) {
  if (!pipeline_) {
    VkShaderModuleCreateInfo info{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    info.codeSize = incremental_ ? sizeof(environment_probe_incremental_comp_spv) : sizeof(environment_probe_prepare_comp_spv);
    info.pCode = incremental_ ? environment_probe_incremental_comp_spv : environment_probe_prepare_comp_spv;
    VkShaderModule module{};
    check(vkCreateShaderModule(device_, &info, nullptr, &module));
    const uint32_t flags[]{uint32_t(profile_),uint32_t(selective_),uint32_t(diffuse_)};
    const VkSpecializationMapEntry entries[]{
        {50,0,sizeof(uint32_t)},{51,sizeof(uint32_t),sizeof(uint32_t)},
        {52,2*sizeof(uint32_t),sizeof(uint32_t)}};
    const VkSpecializationInfo specialization{3, entries, sizeof(flags), flags};
    VkComputePipelineCreateInfo create{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    create.layout = layout;
    create.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    create.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT; create.stage.module = module;
    create.stage.pName = "main";
    create.stage.pSpecializationInfo = &specialization;
    const auto result = vkCreateComputePipelines(device_, VK_NULL_HANDLE, 1, &create, nullptr, &pipeline_);
    vkDestroyShaderModule(device_, module, nullptr); check(result);
  }
  ready_ = false;
  transition(command, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_IMAGE_LAYOUT_GENERAL,
             shaders, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
             VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
  const auto counterBarrier = [&](VkBuffer buffer, VkPipelineStageFlags2 source,
                                  VkAccessFlags2 sourceAccess, VkPipelineStageFlags2 destination,
                                  VkAccessFlags2 destinationAccess) {
    VkBufferMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2};
    barrier.srcStageMask = source; barrier.srcAccessMask = sourceAccess;
    barrier.dstStageMask = destination; barrier.dstAccessMask = destinationAccess;
    barrier.srcQueueFamilyIndex = barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    barrier.buffer = buffer; barrier.size = 16;
    VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
    dependency.bufferMemoryBarrierCount = 1; dependency.pBufferMemoryBarriers = &barrier;
    vkCmdPipelineBarrier2(command, &dependency);
  };
  if (profile_) {
    vkCmdFillBuffer(command, state_.handle, 0, 16, 0);
    counterBarrier(state_.handle, VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
                   VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_SHADER_WRITE_BIT);
  }
  vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline_);
  vkCmdBindDescriptorSets(command, VK_PIPELINE_BIND_POINT_COMPUTE, layout, 0,
                         inputs.size(), inputs.data(), 0, nullptr);
  if (incremental_) {
    const uint32_t force = full;
    vkCmdPushConstants(command, layout, VK_SHADER_STAGE_COMPUTE_BIT, 80, 4, &force);
  }
  vkCmdDispatch(command, (counts[0] + 3) / 4, (counts[1] + 3) / 4, (counts[2] + 3) / 4);
  if (profile_) {
    counterBarrier(state_.handle, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_2_TRANSFER_BIT,
                   VK_ACCESS_2_SHADER_WRITE_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT,
                   VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_READ_BIT);
    const VkBufferCopy copy{0, 0, 16};
    vkCmdCopyBuffer(command, state_.handle, readback_.at(slot).handle, 1, &copy);
    counterBarrier(readback_.at(slot).handle, VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
                   VK_PIPELINE_STAGE_2_HOST_BIT, VK_ACCESS_2_HOST_READ_BIT);
    reported_.at(slot) = true;
  }
  transition(command, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
             VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
             shaders, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
}
void EnvironmentProbeGrid::report(unsigned slot) {
  if (!reported_.at(slot))return;
  const auto *header = static_cast<const uint32_t *>(readback_.at(slot).mapped);
  std::fprintf(stderr, "OVRPROBEWORK slot=%u fresh=%u directional_queries=%u source_checks=%u\n", slot, header[3],header[1],header[2]);
  reported_[slot] = false;
}
void EnvironmentProbeGrid::submitted(const Lighting &lighting) {
  lighting_ = lighting;
  ready_ = true;
}
} // namespace ovr::detail
