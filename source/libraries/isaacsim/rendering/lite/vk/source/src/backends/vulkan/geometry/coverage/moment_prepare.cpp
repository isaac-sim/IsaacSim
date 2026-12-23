// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "moment_prepare.h"
#include "coverage_moments_comp.h"
#include <algorithm>
#include <string>

namespace ovr::detail {
namespace {
void check(VkResult r) {
  if (r == VK_ERROR_OUT_OF_HOST_MEMORY || r == VK_ERROR_OUT_OF_DEVICE_MEMORY)
    throw ComputeProgram::Unavailable("Coverage moment preparation unavailable");
  if (r != VK_SUCCESS) throw std::runtime_error("Coverage moments Vulkan " + std::to_string(r));
}
bool overlap(VkDescriptorBufferInfo a, VkDescriptorBufferInfo b) {
  return a.buffer == b.buffer && a.offset < b.offset + b.range && b.offset < a.offset + a.range;
}
void barrier(VkCommandBuffer cmd, VkPipelineStageFlags source, VkAccessFlags from,
             VkPipelineStageFlags destination, VkAccessFlags to) {
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER}; b.srcAccessMask = from; b.dstAccessMask = to;
  vkCmdPipelineBarrier(cmd, source, destination, 0, 1, &b, 0, nullptr, 0, nullptr);
}
} // namespace

std::array<VkDeviceSize, CoverageMomentPreparation::BindingCount>
CoverageMomentPreparation::bufferBytes(Limits l) {
  if (l.budget > CoverageViewCache::maxBudget || !l.slots || l.slots > CoverageViewCache::maxSlots)
    throw std::invalid_argument("Invalid coverage moment limits");
  const VkDeviceSize jobs = std::max(1u, l.budget);
  return {jobs * sizeof(CoverageViewCache::Job), l.slots * sizeof(CoverageViewCache::Entry),
          jobs * sizeof(CoverageCapture::View), jobs * sizeof(CoverageLayerPreparation::Capture),
          jobs * partialCount * vectors * 16, jobs * sizeof(Record)};
}

CoverageMomentPreparation::CoverageMomentPreparation(VkPhysicalDevice physical, VkDevice device,
                                                     VkPipelineCache cache) : device_(device) {
  try {
    VkPhysicalDeviceProperties p; vkGetPhysicalDeviceProperties(physical, &p);
    const auto& limits = p.limits;
    if (limits.maxComputeSharedMemorySize < vectors * 64 * 16 + 64 ||
        limits.maxComputeWorkGroupInvocations < 64 || limits.maxComputeWorkGroupSize[0] < 64 ||
        limits.maxComputeWorkGroupCount[0] < partialCount || limits.maxComputeWorkGroupCount[1] < CoverageViewCache::maxBudget ||
        limits.maxPerStageDescriptorStorageBuffers < BindingCount || limits.maxDescriptorSetStorageBuffers < BindingCount ||
        limits.maxPerStageDescriptorSamplers < 3 || limits.maxDescriptorSetSamplers < 3 ||
        limits.maxPerStageDescriptorSampledImages < 3 || limits.maxDescriptorSetSampledImages < 3 ||
        limits.maxBoundDescriptorSets < 2 || limits.maxPushConstantsSize < sizeof(Limits))
      throw ComputeProgram::Unavailable("Coverage moment device limits");
    for (const auto format : {VK_FORMAT_D32_SFLOAT, VK_FORMAT_R16G16B16A16_SFLOAT}) {
      VkFormatProperties properties; vkGetPhysicalDeviceFormatProperties(physical, format, &properties);
      if (!(properties.optimalTilingFeatures & VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT))
        throw ComputeProgram::Unavailable("Coverage moment sampled capture format");
    }
    std::array<VkDescriptorSetLayoutBinding, 3> bindings{};
    for (unsigned i = 0; i < bindings.size(); ++i)
      bindings[i] = {i, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr};
    VkDescriptorSetLayoutCreateInfo layout{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    layout.bindingCount = bindings.size(); layout.pBindings = bindings.data();
    check(vkCreateDescriptorSetLayout(device_, &layout, nullptr, &images_));
    const VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 9};
    VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets = 3; pool.poolSizeCount = 1; pool.pPoolSizes = &size;
    check(vkCreateDescriptorPool(device_, &pool, nullptr, &pool_));
    const std::array layouts{images_, images_, images_};
    VkDescriptorSetAllocateInfo allocate{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocate.descriptorPool = pool_; allocate.descriptorSetCount = 3; allocate.pSetLayouts = layouts.data();
    check(vkAllocateDescriptorSets(device_, &allocate, sets_.data()));
    program_ = std::make_unique<ComputeProgram>(physical, device, coverage_moments_comp_spv,
        2, sizeof(Limits), BindingCount, cache, images_);
  } catch (...) { destroy(); throw; }
}
CoverageMomentPreparation::~CoverageMomentPreparation() { destroy(); }
void CoverageMomentPreparation::destroy() {
  program_.reset();
  vkDestroyDescriptorPool(device_, pool_, nullptr);
  vkDestroyDescriptorSetLayout(device_, images_, nullptr);
}

void CoverageMomentPreparation::prepare(unsigned frame,
    const std::array<VkDescriptorBufferInfo, BindingCount>& buffers, VkDescriptorBufferInfo work,
    const std::array<VkDescriptorImageInfo, 3>& images, Limits limits) {
  auto& f = frames_.at(frame); f.ready = false;
  const auto bytes = bufferBytes(limits);
  const auto& deviceLimits = program_->limits;
  const auto valid = [](VkDescriptorBufferInfo b) {
    return b.buffer && b.range && b.range != VK_WHOLE_SIZE && b.offset <= UINT64_MAX - b.range;
  };
  if (!valid(work) || work.offset % 4 || work.range < CoverageViewCache::headerWords * 4)
    throw std::invalid_argument("Invalid moment indirect range");
  for (unsigned i = 0; i < buffers.size(); ++i) {
    const auto b = buffers[i];
    if (!valid(b) || b.offset % deviceLimits.minStorageBufferOffsetAlignment ||
        b.range < bytes[i] || b.range > deviceLimits.maxStorageBufferRange || overlap(b, work))
      throw std::invalid_argument("Invalid moment buffer range");
    for (unsigned j = 0; j < i; ++j)
      if (overlap(b, buffers[j])) throw std::invalid_argument("Aliased moment buffers");
  }
  for (unsigned i = 0; i < images.size(); ++i) {
    const auto image = images[i];
    if (!image.imageView || !image.sampler ||
        (image.imageLayout != VK_IMAGE_LAYOUT_GENERAL && image.imageLayout != VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL &&
         !(i == 0 && image.imageLayout == VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL)))
      throw std::invalid_argument("Invalid moment capture image");
    for (unsigned j = 0; j < i; ++j)
      if (image.imageView == images[j].imageView) throw std::invalid_argument("Aliased moment capture views");
  }
  std::array<VkWriteDescriptorSet, BindingCount + 3> writes{};
  for (unsigned i = 0; i < writes.size(); ++i) {
    auto& write = writes[i]; write = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    write.descriptorCount = 1;
    if (i < BindingCount) {
      write.dstSet = program_->sets[frame]; write.dstBinding = i;
      write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER; write.pBufferInfo = &buffers[i];
    } else {
      write.dstSet = sets_[frame]; write.dstBinding = i - BindingCount;
      write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER; write.pImageInfo = &images[i - BindingCount];
    }
  }
  vkUpdateDescriptorSets(device_, writes.size(), writes.data(), 0, nullptr);
  f = {work, limits, true};
}

void CoverageMomentPreparation::record(VkCommandBuffer cmd, unsigned frame) {
  const auto& f = frames_.at(frame);
  if (!cmd || !f.ready) throw std::logic_error("Unprepared coverage moments");
  if (!f.limits.budget) return;
  barrier(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT,
          VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT | VK_ACCESS_INDIRECT_COMMAND_READ_BIT);
  const VkDescriptorSet sets[]{program_->sets[frame], sets_[frame]};
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program_->layout, 0, 2, sets, 0, nullptr);
  vkCmdPushConstants(cmd, program_->layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(f.limits), &f.limits);
  for (unsigned phase = 0; phase < 2; ++phase) {
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program_->pipelines[phase]);
    vkCmdDispatchIndirect(cmd, f.work.buffer, f.work.offset +
        (phase ? CoverageViewCache::Single : CoverageViewCache::Texels));
    barrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_ACCESS_SHADER_WRITE_BIT,
            VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT);
  }
  barrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_ACCESS_SHADER_WRITE_BIT,
          VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_ACCESS_MEMORY_READ_BIT);
}
} // namespace ovr::detail
