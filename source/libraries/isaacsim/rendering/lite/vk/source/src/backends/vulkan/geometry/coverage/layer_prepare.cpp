// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "layer_prepare.h"
#include "coverage_layers_comp.h"
#include "coverage_surface_layers_comp.h"
#include <algorithm>
#include <string>

namespace ovr::detail {
namespace {
void check(VkResult result) {
  if (result == VK_ERROR_OUT_OF_HOST_MEMORY || result == VK_ERROR_OUT_OF_DEVICE_MEMORY ||
      result == VK_ERROR_FORMAT_NOT_SUPPORTED)
    throw ComputeProgram::Unavailable("Coverage image preparation unavailable");
  if (result != VK_SUCCESS)
    throw std::runtime_error("Coverage preparation Vulkan error " + std::to_string(result));
}
void barrier(VkCommandBuffer cmd, VkPipelineStageFlags source, VkAccessFlags from,
             VkPipelineStageFlags destination, VkAccessFlags to) {
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
  b.srcAccessMask = from; b.dstAccessMask = to;
  vkCmdPipelineBarrier(cmd, source, destination, 0, 1, &b, 0, nullptr, 0, nullptr);
}
bool overlap(VkDescriptorBufferInfo a, VkDescriptorBufferInfo b) {
  return a.buffer == b.buffer && a.offset < b.offset + b.range && b.offset < a.offset + a.range;
}
} // namespace
std::array<VkDeviceSize, CoverageLayerPreparation::BindingCount>
CoverageLayerPreparation::bufferBytes(Limits l) {
  if (l.budget > CoverageViewCache::maxBudget || !l.slots || l.slots > CoverageViewCache::maxSlots ||
      l.firstMip >= levels)
    throw std::invalid_argument("Invalid coverage preparation limits");
  const VkDeviceSize jobs = std::max(1u, l.budget);
  return {jobs * statisticWords * 4, jobs * countTexels * 16,
          jobs * sizeof(CoverageViewCache::Job), l.slots * sizeof(CoverageViewCache::Entry),
          jobs * 4, l.slots * sizeof(Metadata), jobs * sizeof(Capture)};
}
VkDeviceSize CoverageLayerPreparation::surfaceBytes(Limits l) {
  bufferBytes(l);
  return VkDeviceSize(std::max(1u,l.budget))*countTexels*128;
}
CoverageLayerPreparation::CoverageLayerPreparation(VkPhysicalDevice physical, VkDevice device, VkPipelineCache cache,
                                                 bool surface)
    : device_(device), surface_(surface) {
  try {
    VkPhysicalDeviceProperties properties;vkGetPhysicalDeviceProperties(physical,&properties);
    maxSurfaceSlots_=properties.limits.maxImageArrayLayers/4;
    VkFormatProperties format;
    vkGetPhysicalDeviceFormatProperties(physical, VK_FORMAT_R16G16B16A16_SFLOAT, &format);
    const VkFormatFeatureFlags required = VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT |
        VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT;
    if ((format.optimalTilingFeatures & required) != required)
      throw ComputeProgram::Unavailable("Coverage RGBA16F storage/filtering unavailable");
    vkGetPhysicalDeviceFormatProperties(physical, VK_FORMAT_R16G16B16A16_UINT, &format);
    if (!(format.optimalTilingFeatures & VK_FORMAT_FEATURE_STORAGE_IMAGE_BIT))
      throw ComputeProgram::Unavailable("Coverage RGBA16UI storage unavailable");
    const VkDescriptorSetLayoutBinding bindings[]{
        {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {3, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {4, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {5, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr}};
    VkDescriptorSetLayoutCreateInfo layout{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    layout.bindingCount = surface_ ? 6 : 2; layout.pBindings = bindings;
    check(vkCreateDescriptorSetLayout(device_, &layout, nullptr, &images_));
    const VkDescriptorPoolSize sizes[]{
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 3 * levels * (surface_ ? 3u : 1u)},
        {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 3 * levels * (surface_ ? 3u : 1u)}};
    VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets = 3 * levels; pool.poolSizeCount = 2; pool.pPoolSizes = sizes;
    check(vkCreateDescriptorPool(device_, &pool, nullptr, &pool_));
    std::array<VkDescriptorSetLayout, levels> layouts; layouts.fill(images_);
    VkDescriptorSetAllocateInfo allocation{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocation.descriptorPool = pool_; allocation.descriptorSetCount = levels;
    allocation.pSetLayouts = layouts.data();
    for (auto& sets : sets_) check(vkAllocateDescriptorSets(device_, &allocation, sets.data()));
    program_ = std::make_unique<ComputeProgram>(physical, device_,
        surface_ ? std::span<const uint32_t>(coverage_surface_layers_comp_spv) : coverage_layers_comp_spv,
        9, sizeof(Push), BindingCount + unsigned(surface_), cache, images_);
  } catch (...) { destroy(); throw; }
}
CoverageLayerPreparation::~CoverageLayerPreparation() { destroy(); }
void CoverageLayerPreparation::destroy() {
  program_.reset();
  vkDestroyDescriptorPool(device_, pool_, nullptr);
  vkDestroyDescriptorSetLayout(device_, images_, nullptr);
}
void CoverageLayerPreparation::prepare(unsigned frame,
    const std::array<VkDescriptorBufferInfo, BindingCount>& buffers,
    VkDescriptorBufferInfo work, VkDescriptorImageInfo capture,
    std::span<const VkImageView> targets, Limits limits, const Surface* surface) {
  auto& slot = frames_.at(frame); slot.ready = false;
  const auto bytes = bufferBytes(limits);
  const auto& device = program_->limits;
  if(surface_ != bool(surface))throw std::invalid_argument("Coverage surface payload mode mismatch");
  if(surface) {
    const auto imageValid=[](VkDescriptorImageInfo image) {
      return image.imageView && image.sampler &&
          (image.imageLayout==VK_IMAGE_LAYOUT_GENERAL || image.imageLayout==VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    };
    const auto targetsValid=[&](auto views) {
      return views.size()==levels-limits.firstMip-surface->omittedFineMips && std::all_of(views.begin(),views.end(),[](auto v){return v!=VK_NULL_HANDLE;});
    };
    if(surface->omittedFineMips>=levels-limits.firstMip || limits.slots>maxSurfaceSlots_ || !imageValid(surface->albedo) || !imageValid(surface->normals) ||
       !targetsValid(surface->albedoTargets) || !targetsValid(surface->normalTargets) ||
       !surface->sums.buffer || surface->sums.range<surfaceBytes(limits) || surface->sums.range>device.maxStorageBufferRange ||
       surface->sums.offset%device.minStorageBufferOffsetAlignment || surface->sums.offset>UINT64_MAX-surface->sums.range ||
       overlap(surface->sums,work))throw std::invalid_argument("Invalid coverage surface payload");
  }
  if (!work.buffer || work.offset % 4 || work.range < CoverageViewCache::headerWords * 4 ||
      work.offset > UINT64_MAX - work.range || !capture.imageView || !capture.sampler ||
      (capture.imageLayout != VK_IMAGE_LAYOUT_GENERAL &&
       capture.imageLayout != VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL &&
       capture.imageLayout != VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL &&
       capture.imageLayout != VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL) ||
      targets.size() != levels - limits.firstMip ||
      std::any_of(targets.begin(), targets.end(), [](auto v) { return !v; }))
    throw std::invalid_argument("Invalid coverage preparation images/work");
  for (unsigned i = 0; i < BindingCount; ++i) {
    const auto& b = buffers[i];
    if (!b.buffer || b.range < bytes[i] || b.range > device.maxStorageBufferRange ||
        b.offset % 4 || b.offset % device.minStorageBufferOffsetAlignment ||
        b.offset > UINT64_MAX - b.range || overlap(b, work) || (surface && overlap(b,surface->sums)))
      throw std::invalid_argument("Invalid coverage preparation buffer");
    for (unsigned j = 0; j < i; ++j)
      if (overlap(b, buffers[j])) throw std::invalid_argument("Aliased coverage preparation buffers");
  }
  std::array<VkWriteDescriptorSet, BindingCount+1> writes{};
  const unsigned writeCount=BindingCount+unsigned(surface_);
  for (unsigned i = 0; i < writeCount; ++i) {
    writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    writes[i].dstSet = program_->sets[frame]; writes[i].dstBinding = i;
    writes[i].descriptorCount = 1; writes[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    writes[i].pBufferInfo = i<BindingCount ? &buffers[i] : &surface->sums;
  }
  vkUpdateDescriptorSets(device_, writeCount, writes.data(), 0, nullptr);
  for (unsigned mip = 0; mip < targets.size(); ++mip) {
    VkDescriptorImageInfo output{VK_NULL_HANDLE, targets[mip], VK_IMAGE_LAYOUT_GENERAL};
    const auto surfaceMip=surface && mip>surface->omittedFineMips?mip-surface->omittedFineMips:0;
    const VkDescriptorImageInfo images[]{capture,output,surface ? surface->albedo : VkDescriptorImageInfo{},
        surface ? surface->normals : VkDescriptorImageInfo{},
        {VK_NULL_HANDLE,surface ? surface->albedoTargets[surfaceMip] : VK_NULL_HANDLE,VK_IMAGE_LAYOUT_GENERAL},
        {VK_NULL_HANDLE,surface ? surface->normalTargets[surfaceMip] : VK_NULL_HANDLE,VK_IMAGE_LAYOUT_GENERAL}};
    VkWriteDescriptorSet imageWrites[6]{};
    const unsigned imageCount=surface_ ? 6 : 2;
    for (unsigned i = 0; i < imageCount; ++i) {
      imageWrites[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
      imageWrites[i].dstSet = sets_[frame][mip]; imageWrites[i].dstBinding = i;
      imageWrites[i].descriptorCount = 1;
      imageWrites[i].descriptorType = i==1 || i>=4 ? VK_DESCRIPTOR_TYPE_STORAGE_IMAGE : VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
      imageWrites[i].pImageInfo = &images[i];
    }
    vkUpdateDescriptorSets(device_, imageCount, imageWrites, 0, nullptr);
  }
  slot = {buffers, work, limits, surface?surface->omittedFineMips:0u, true};
}
void CoverageLayerPreparation::dispatch(VkCommandBuffer cmd, unsigned frame,
    uint32_t phase, uint32_t size, uint32_t first, uint32_t previous,
    uint32_t mip, CoverageViewCache::Dispatch offset) {
  const auto& s = frames_[frame];
  const Push push{s.limits.budget, s.limits.slots, size, first, previous, side >> s.limits.firstMip,
      side >> (s.limits.firstMip+s.surfaceMipOffset)};
  // Fine levels still produce exact integer counts for the retained mips. They
  // bind a valid resident view but suppress image writes in the shader.
  const auto residentMip = mip > s.limits.firstMip ? mip - s.limits.firstMip : 0;
  const VkDescriptorSet sets[]{program_->sets[frame], sets_[frame][residentMip]};
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program_->pipelines[phase]);
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program_->layout, 0, 2, sets, 0, nullptr);
  vkCmdPushConstants(cmd, program_->layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), &push);
  vkCmdDispatchIndirect(cmd, s.work.buffer, s.work.offset + offset);
  barrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_ACCESS_SHADER_WRITE_BIT,
          VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT);
}
void CoverageLayerPreparation::record(VkCommandBuffer cmd, unsigned frame) {
  const auto& s = frames_.at(frame);
  if (!cmd || !s.ready) throw std::logic_error("Unprepared coverage layers");
  if (!s.limits.budget) return;
  barrier(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT,
          VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT | VK_ACCESS_INDIRECT_COMMAND_READ_BIT);
  using C = CoverageViewCache;
  // Initialize only GPU-selected jobs. A warm cache dispatches zero work and
  // does not clear the whole scratch allocation on every frame.
  dispatch(cmd, frame, 8, side, 0, 0, 0, C::Mip64);
  dispatch(cmd, frame, 0, side, 0, 0, 0, C::Texels);
  dispatch(cmd, frame, 1, side, 0, 0, 0, C::Single);
  for (unsigned shift : {16u, 8u, 0u}) {
    dispatch(cmd, frame, 2, shift, 0, 0, 0, C::Texels);
    dispatch(cmd, frame, 3, shift, 0, 0, 0, C::Targets);
  }
  dispatch(cmd, frame, 4, side, 0, 0, 0, C::Texels);
  dispatch(cmd, frame, 6, side, 0, 0, 0, C::Single);
  uint32_t first = side * side, previous = 0, mip = 1;
  for (uint32_t size = side / 2; size; size /= 2, ++mip) {
    const auto groups = size == 64 ? C::Mip64 : size == 32 ? C::Mip32 : size == 16 ? C::Mip16 : C::Single;
    dispatch(cmd, frame, 5, size, first, previous, mip, groups);
    previous = first; first += size * size;
  }
  dispatch(cmd, frame, 7, side, 0, 0, 0, C::Single);
  barrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_ACCESS_SHADER_WRITE_BIT,
          VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_ACCESS_MEMORY_READ_BIT);
}
} // namespace ovr::detail
