// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "regional_admission.h"
#include "regional_admission_comp.h"
#include <algorithm>
#include <cmath>
#include <ovr/scene.h>
#include <stdexcept>

namespace ovr::detail {
namespace {
struct Push {
  std::array<float, 16> matrix;
  std::array<uint32_t, 4> limits; // sources, prototypes, request capacity, mask capacity
  std::array<uint32_t, 4> offsets; // source flags, reverse map, visibility, blocks
  std::array<uint32_t, 4> options; // bins, transform classes, maximum X groups, preserve failures
};
static_assert(sizeof(Push) == 112);
void barrier(VkCommandBuffer cmd, VkPipelineStageFlags source, VkAccessFlags access,
             VkPipelineStageFlags target, VkAccessFlags targetAccess) {
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
  b.srcAccessMask = access; b.dstAccessMask = targetAccess;
  vkCmdPipelineBarrier(cmd, source, target, 0, 1, &b, 0, nullptr, 0, nullptr);
}
void computeBarrier(VkCommandBuffer cmd) {
  barrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_ACCESS_SHADER_WRITE_BIT,
          VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT,
          VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT |
              VK_ACCESS_INDIRECT_COMMAND_READ_BIT);
}
Push parameters(RegionalAdmission::Limits l, RegionalAdmission::Layout o,
                uint32_t groups, bool preserve = false) {
  return {{}, {l.sources, l.prototypes, l.requests, l.maskWords},
      {o.sourceFlagsFirst, o.requestSourcesFirst, o.visibilityFirst, o.blocksFirst},
      {l.bins, uint32_t(l.transformClasses), groups, uint32_t(preserve)}};
}
} // namespace
RegionalAdmission::Layout RegionalAdmission::layout(Limits l) {
  constexpr uint32_t capacity = 1u << 20;
  if (l.sources > capacity || l.prototypes > capacity ||
      (l.sources && !l.prototypes) || !l.requests || l.requests > capacity ||
      !l.maskWords || l.maskWords > (4u << 20) || !l.bins ||
      uint64_t(l.bins) + l.requests > UINT32_MAX)
    throw std::invalid_argument("Invalid regional admission limits");
  Layout o;
  o.sourceFlagsFirst = HeaderWords;
  o.requestSourcesFirst = o.sourceFlagsFirst + l.sources;
  o.visibilityFirst = o.requestSourcesFirst + l.requests;
  o.blocksFirst = (o.visibilityFirst + (l.sources + 31) / 32 + 3) & ~3u;
  o.totalWords = o.blocksFirst + ((l.sources + 63) / 64) * 4;
  return o;
}
RegionalAdmission::RegionalAdmission(VkPhysicalDevice physical, VkDevice device)
    : device_(device), program_(physical, device, regional_admission_comp_spv,
                                6, sizeof(Push), BindingCount) {}
void RegionalAdmission::prepare(unsigned index,
    const std::array<VkDescriptorBufferInfo, BindingCount>& buffers, Limits l) {
  auto& s = slots_.at(index);
  s.ready = false;
  const auto o = layout(l);
  if (!program_.limits.maxComputeWorkGroupCount[0] ||
      program_.limits.maxPerStageResources < BindingCount)
    throw ComputeProgram::Unavailable("Regional admission device limits unavailable");
  const VkDeviceSize minimum[]{VkDeviceSize(l.prototypes) * sizeof(Prototype),
      VkDeviceSize(l.sources) * sizeof(Candidate), sizeof(Instance),
      VkDeviceSize(o.totalWords) * 4, VkDeviceSize(l.requests) * sizeof(RegionalWork::Request),
      VkDeviceSize(l.requests) * sizeof(RegionalDraw::Request),
      (VkDeviceSize(RegionalWork::headerWords) +
       VkDeviceSize(l.requests) * (l.transformClasses ? 2 : 1) + l.maskWords) * 4,
      (VkDeviceSize(l.bins) + l.requests) * 16};
  for (unsigned i = 0; i < BindingCount; ++i) {
    const auto& b = buffers[i];
    if (!b.buffer || b.range < std::max(VkDeviceSize(4), minimum[i]) ||
        b.range == VK_WHOLE_SIZE || b.range > program_.limits.maxStorageBufferRange ||
        b.offset % program_.limits.minStorageBufferOffsetAlignment ||
        b.offset > UINT64_MAX - b.range ||
        ((i == Scratch || i == Control) && b.offset % sizeof(uint32_t)))
      throw std::invalid_argument("Invalid regional admission buffer range/alignment");
    for (unsigned j = 0; j < i; ++j)
      if ((i >= Scratch || j >= Scratch) && b.buffer == buffers[j].buffer &&
          b.offset < buffers[j].offset + buffers[j].range &&
          buffers[j].offset < b.offset + b.range)
        throw std::invalid_argument("Overlapping regional admission writable buffers");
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
  s = {buffers[Scratch], buffers[Control], l, o, true};
}
void RegionalAdmission::record(VkCommandBuffer cmd, unsigned index,
                                const RegionalWork::Camera& camera) const {
  const auto& s = slots_.at(index);
  if (!s.ready || !std::isfinite(camera.width) || !std::isfinite(camera.height) ||
      camera.width <= 0 || camera.height <= 0 ||
      !std::all_of(camera.viewProjection.begin(), camera.viewProjection.end(),
                   [](float v) { return std::isfinite(v); }))
    throw std::invalid_argument("Unprepared regional admission or invalid camera");
  barrier(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
          VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_TRANSFER_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
          VK_ACCESS_TRANSFER_WRITE_BIT | VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT);
  vkCmdFillBuffer(cmd, s.scratch.buffer, s.scratch.offset, HeaderWords * 4, 0);
  if (s.limits.sources)
    vkCmdFillBuffer(cmd, s.scratch.buffer, s.scratch.offset + s.offsets.sourceFlagsFirst * 4,
                    VkDeviceSize(s.limits.sources) * 4, fallbackStatus);
  const auto controlWords = RegionalWork::headerWords +
      s.limits.requests * (s.limits.transformClasses ? 2u : 1u);
  vkCmdFillBuffer(cmd, s.control.buffer, s.control.offset, VkDeviceSize(controlWords) * 4, 0);
  barrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_WRITE_BIT,
          VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
          VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT);
  auto push = parameters(s.limits, s.offsets, program_.limits.maxComputeWorkGroupCount[0]);
  push.matrix = camera.viewProjection;
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program_.layout,
                          0, 1, &program_.sets[index], 0, nullptr);
  vkCmdPushConstants(cmd, program_.layout, VK_SHADER_STAGE_COMPUTE_BIT,
                     0, sizeof(push), &push);
  const auto blocks = (s.limits.sources + 63) / 64;
  const auto groups = std::min(blocks, program_.limits.maxComputeWorkGroupCount[0]);
  for (unsigned phase = 0; phase < 5; ++phase) {
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program_.pipelines[phase]);
    if (phase == 4)
      vkCmdDispatchIndirect(cmd, s.scratch.buffer, s.scratch.offset + MaskDispatch * 4);
    else if (phase == 1 || phase == 3)
      vkCmdDispatch(cmd, 1, 1, 1);
    else if (groups)
      vkCmdDispatch(cmd, groups, 1, 1);
    computeBarrier(cmd);
  }
}
void RegionalAdmission::recordStatuses(VkCommandBuffer cmd, unsigned index,
                                        bool preserveFailures) const {
  const auto& s = slots_.at(index);
  if (!s.ready)
    throw std::invalid_argument("Unprepared regional admission status publication");
  computeBarrier(cmd);
  const auto push = parameters(s.limits, s.offsets,
                              program_.limits.maxComputeWorkGroupCount[0], preserveFailures);
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program_.layout,
                          0, 1, &program_.sets[index], 0, nullptr);
  vkCmdPushConstants(cmd, program_.layout, VK_SHADER_STAGE_COMPUTE_BIT,
                     0, sizeof(push), &push);
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program_.pipelines[5]);
  vkCmdDispatchIndirect(cmd, s.scratch.buffer, s.scratch.offset + StatusDispatch * 4);
  barrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_ACCESS_SHADER_WRITE_BIT,
          VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
          VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT);
}
} // namespace ovr::detail
