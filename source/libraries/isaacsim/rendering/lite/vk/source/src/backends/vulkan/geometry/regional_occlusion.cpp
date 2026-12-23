// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "regional_occlusion.h"
#include "regional_occlusion_comp.h"
#include <algorithm>
#include <cmath>
#include <ovr/geometry_regional_lod.h>

namespace ovr::detail {
namespace {
struct Push {
  std::array<float, 16> matrix;
  std::array<uint32_t, 4> limits; // requests, mask words, specifications, mask offset
  std::array<uint32_t, 4> viewport;
};
static_assert(sizeof(Push) == 96);
VkDescriptorSetLayout requireHierarchy(VkPhysicalDevice physical, VkDescriptorSetLayout layout) {
  if (!layout)
    throw std::invalid_argument("Missing regional occlusion hierarchy layout");
  if (!RegionalOcclusion::supported(physical))
    throw ComputeProgram::Unavailable("Regional occlusion device limits unavailable");
  return layout;
}
void barrier(VkCommandBuffer cmd, VkPipelineStageFlags source, VkAccessFlags access,
             VkPipelineStageFlags target, VkAccessFlags targetAccess) {
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
  b.srcAccessMask = access; b.dstAccessMask = targetAccess;
  vkCmdPipelineBarrier(cmd, source, target, 0, 1, &b, 0, nullptr, 0, nullptr);
}
} // namespace
bool RegionalOcclusion::supported(VkPhysicalDevice physical) {
  VkPhysicalDeviceProperties p;
  vkGetPhysicalDeviceProperties(physical, &p);
  const auto& l = p.limits;
  return l.maxPerStageDescriptorStorageBuffers >= BindingCount &&
      l.maxDescriptorSetStorageBuffers >= BindingCount &&
      l.maxPerStageDescriptorSampledImages >= 1 && l.maxDescriptorSetSampledImages >= 1 &&
      l.maxPerStageDescriptorSamplers >= 1 && l.maxDescriptorSetSamplers >= 1 &&
      l.maxPerStageResources >= BindingCount + 1 && l.maxBoundDescriptorSets >= 2 &&
      l.maxPushConstantsSize >= sizeof(Push) && l.maxComputeWorkGroupInvocations >= 64 &&
      l.maxComputeWorkGroupSize[0] >= 64 && l.maxComputeWorkGroupCount[0] > 0;
}
RegionalOcclusion::RegionalOcclusion(VkPhysicalDevice physical, VkDevice device,
                                     VkDescriptorSetLayout hierarchyLayout)
    : device_(device), program_(physical, device, regional_occlusion_comp_spv, 1,
          sizeof(Push), BindingCount, VK_NULL_HANDLE, requireHierarchy(physical, hierarchyLayout)) {}
void RegionalOcclusion::prepare(unsigned index,
    const std::array<VkDescriptorBufferInfo, BindingCount>& buffers, Limits l) {
  auto& slot = slots_.at(index);
  slot.ready = false;
  if (!l.requests || l.requests > (1u << 20) || !l.maskWords ||
      l.maskWords > (4u << 20) ||
      uint64_t(l.specificationFirst) + l.requests > UINT32_MAX)
    throw std::invalid_argument("Invalid regional occlusion limits");
  const uint32_t maskFirst = RegionalWork::headerWords +
      l.requests * (l.transformClasses ? 2u : 1u);
  const VkDeviceSize minimum[]{sizeof(geometry::LodRegionCluster),
      VkDeviceSize(l.requests) * sizeof(RegionalWork::Request), sizeof(Instance),
      VkDeviceSize(maskFirst + l.maskWords) * 4,
      (VkDeviceSize(l.specificationFirst) + l.requests) * 16};
  for (unsigned i = 0; i < BindingCount; ++i) {
    const auto& b = buffers[i];
    if (!b.buffer || b.range < minimum[i] || b.range == VK_WHOLE_SIZE ||
        b.range > program_.limits.maxStorageBufferRange ||
        b.offset % program_.limits.minStorageBufferOffsetAlignment ||
        (i == Control && b.offset % sizeof(uint32_t)) ||
        b.offset > UINT64_MAX - b.range)
      throw std::invalid_argument("Invalid regional occlusion buffer");
    for (unsigned j = 0; j < i; ++j)
      if ((i == Control || j == Control) && b.buffer == buffers[j].buffer &&
          b.offset < buffers[j].offset + buffers[j].range &&
          buffers[j].offset < b.offset + b.range)
        throw std::invalid_argument("Overlapping regional occlusion control buffer");
  }
  std::array<VkWriteDescriptorSet, BindingCount> writes{};
  for (uint32_t i = 0; i < BindingCount; ++i) {
    auto& w = writes[i];
    w = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet = program_.sets[index]; w.dstBinding = i;
    w.descriptorCount = 1; w.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    w.pBufferInfo = &buffers[i];
  }
  vkUpdateDescriptorSets(device_, BindingCount, writes.data(), 0, nullptr);
  slot = {buffers[Control], l, true};
}
void RegionalOcclusion::record(VkCommandBuffer cmd, unsigned index,
    const RegionalWork::Camera& camera, VkDescriptorSet hierarchy) const {
  const auto& s = slots_.at(index);
  if (!s.ready || !hierarchy || !std::isfinite(camera.width) ||
      !std::isfinite(camera.height) || camera.width < 1 || camera.height < 1 ||
      double(camera.width) > double(INT32_MAX) || double(camera.height) > double(INT32_MAX) ||
      !std::all_of(camera.viewProjection.begin(), camera.viewProjection.end(),
                   [](float f) { return std::isfinite(f); }))
    throw std::invalid_argument("Unprepared regional occlusion or invalid camera");
  barrier(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
          VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_WRITE_BIT);
  vkCmdFillBuffer(cmd, s.control.buffer, s.control.offset + testedWord * 4, 2 * 4, 0);
  vkCmdFillBuffer(cmd, s.control.buffer, s.control.offset + activeWord * 4, 4, 1);
  barrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_WRITE_BIT,
          VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT |
              (s.limits.gpuRequestCount ? VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT : 0),
          VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT |
              (s.limits.gpuRequestCount ? VK_ACCESS_INDIRECT_COMMAND_READ_BIT : 0));
  const auto& l = s.limits;
  const Push push{camera.viewProjection,
      {l.requests, l.maskWords, l.specificationFirst,
       RegionalWork::headerWords + l.requests * (l.transformClasses ? 2u : 1u)},
      {uint32_t(camera.width), uint32_t(camera.height), uint32_t(l.gpuRequestCount), 0}};
  const VkDescriptorSet sets[]{program_.sets[index], hierarchy};
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program_.layout,
                          0, 2, sets, 0, nullptr);
  vkCmdPushConstants(cmd, program_.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                     sizeof(push), &push);
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program_.pipelines[0]);
  if (l.gpuRequestCount)
    vkCmdDispatchIndirect(cmd, s.control.buffer,
                          s.control.offset + RegionalWork::finalDispatchWord * 4);
  else
    vkCmdDispatch(cmd, std::min(l.requests, program_.limits.maxComputeWorkGroupCount[0]), 1, 1);
  barrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_ACCESS_SHADER_WRITE_BIT,
          VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
          VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT |
              VK_ACCESS_INDIRECT_COMMAND_READ_BIT);
}
} // namespace ovr::detail
