// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "regional_draw.h"
#include "regional_draw_comp.h"
#include "regional_work.h"
#include <algorithm>
#include <ovr/geometry_regional_lod.h>
#include <stdexcept>
#include <string>
namespace ovr::detail {
namespace {

void barrier(VkCommandBuffer cmd, VkPipelineStageFlags source,
             VkAccessFlags access, VkPipelineStageFlags target,
             VkAccessFlags targetAccess) {
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
  b.srcAccessMask = access;
  b.dstAccessMask = targetAccess;
  vkCmdPipelineBarrier(cmd, source, target, 0, 1, &b, 0, nullptr, 0, nullptr);
}
void computeBarrier(VkCommandBuffer cmd) {
  barrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_ACCESS_SHADER_WRITE_BIT,
          VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT |
              VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT,
          VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT |
              VK_ACCESS_INDIRECT_COMMAND_READ_BIT);
}
} // namespace
std::array<VkDeviceSize, 3> RegionalDraw::scratchBytes(Limits limits) {
  constexpr uint32_t cap = 1u << 20;
  if (limits.requests > cap || !limits.workCapacity ||
      limits.workCapacity > cap || !limits.bins || limits.bins > cap ||
      !limits.indexCapacity || limits.indexCapacity > cap * 384u)
    throw std::invalid_argument("Invalid regional GPU draw limits");
  return {VkDeviceSize(limits.bins) * binWords * 4,
          VkDeviceSize(limits.indexCapacity) * 4,
          fallbackOffset(limits) + VkDeviceSize(limits.requests) *
                                       sizeof(VkDrawIndexedIndirectCommand)};
}
RegionalDraw::RegionalDraw(VkPhysicalDevice physical, VkDevice device)
    : device_(device),
      program_(physical, device, regional_draw_comp_spv, 4, 24) {
  static_assert(BindingCount == ComputeProgram::bindingCount);
}
RegionalDraw::~RegionalDraw() = default;
void RegionalDraw::prepare(
    unsigned index,
    const std::array<VkDescriptorBufferInfo, BindingCount> &buffers,
    Limits limits) {
  const auto bytes = scratchBytes(limits);
  auto &slot = slots_.at(index);
  const auto maxGroups = program_.limits.maxComputeWorkGroupCount;
  if ((std::max({limits.requests, limits.bins, limits.workCapacity}) + 63) /
              64 >
          maxGroups[0] ||
      (uint64_t(limits.workCapacity) + maxGroups[0] - 1) / maxGroups[0] >
          maxGroups[1])
    throw std::length_error("Regional GPU draw dispatch exceeds device limits");
  for (const auto &b : buffers)
    if (!b.buffer || !b.range || b.range == VK_WHOLE_SIZE ||
        b.range > program_.limits.maxStorageBufferRange ||
        b.offset % program_.limits.minStorageBufferOffsetAlignment ||
        b.offset > UINT64_MAX - b.range)
      throw std::invalid_argument(
          "Invalid regional GPU draw buffer range/alignment");
  if (buffers[Clusters].range < sizeof(geometry::LodRegionCluster) ||
      buffers[TriangleWords].range < 4 ||
      buffers[Requests].range <
          VkDeviceSize(limits.requests) * sizeof(Request) ||
      buffers[SelectionControl].range <
          VkDeviceSize(RegionalWork::headerWords + limits.requests) * 4 ||
      buffers[SelectedWork].range < VkDeviceSize(limits.workCapacity) * 16)
    throw std::invalid_argument("Incomplete regional GPU draw inputs");
  for (unsigned i = 0; i < 3; ++i)
    if (buffers[Bins + i].range < bytes[i])
      throw std::length_error(
          "Insufficient regional GPU draw scratch capacity");
  if (buffers[SelectionControl].offset % 4 || buffers[Bins].offset % 4)
    throw std::invalid_argument("Unaligned regional GPU indirect commands");
  // SelectionControl is also writable; compare every pair where either side
  // is writable, allowing only disjoint suballocations of a shared buffer.
  for (unsigned i = 0; i < BindingCount; ++i)
    for (unsigned j = 0; j < i; ++j)
      if ((i == SelectionControl || j == SelectionControl || i >= Bins ||
           j >= Bins) &&
          buffers[i].buffer == buffers[j].buffer &&
          buffers[i].offset < buffers[j].offset + buffers[j].range &&
          buffers[j].offset < buffers[i].offset + buffers[i].range)
        throw std::invalid_argument("Overlapping regional GPU draw buffers");
  std::array<VkWriteDescriptorSet, BindingCount> writes{};
  for (uint32_t i = 0; i < BindingCount; ++i) {
    auto &w = writes[i];
    w = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet = program_.sets[index];
    w.dstBinding = i;
    w.descriptorCount = 1;
    w.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    w.pBufferInfo = &buffers[i];
  }
  vkUpdateDescriptorSets(device_, BindingCount, writes.data(), 0, nullptr);
  slot.control = buffers[SelectionControl];
  slot.bins = buffers[Bins];
  slot.offsetBase = UINT32_MAX;
  const auto &bins = buffers[Bins], &offsets = buffers[Offsets];
  if (bins.buffer == offsets.buffer &&
      offsets.offset >= bins.offset + bins.range &&
      (offsets.offset - bins.offset) % 4 == 0 &&
      (offsets.offset - bins.offset) / 4 < UINT32_MAX &&
      offsets.offset + offsets.range - bins.offset <=
          program_.limits.maxStorageBufferRange)
    slot.offsetBase = uint32_t((offsets.offset - bins.offset) / 4);
  slot.limits = limits;
  slot.ready = true;
}
void RegionalDraw::record(VkCommandBuffer cmd, unsigned index) const {
  const auto &slot = slots_.at(index);
  if (!slot.ready)
    throw std::logic_error("Unprepared regional GPU draw slot");
  const auto l = slot.limits;
  // RegionalWork has just written this control buffer. Order both reads and
  // writes before reusing its spare header words and this slot's bin scratch.
  barrier(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
          VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_WRITE_BIT);
  vkCmdFillBuffer(cmd, slot.control.buffer, slot.control.offset + 11 * 4, 5 * 4,
                  0);
  vkCmdFillBuffer(cmd, slot.bins.buffer, slot.bins.offset, scratchBytes(l)[0],
                  0);
  barrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_WRITE_BIT,
          VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
          VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT);
  const std::array<uint32_t, 6> push{
      l.requests,
      l.workCapacity,
      l.bins,
      l.indexCapacity,
      program_.limits.maxComputeWorkGroupCount[0],
      slot.offsetBase};
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program_.layout,
                          0, 1, &program_.sets[index], 0, nullptr);
  vkCmdPushConstants(cmd, program_.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                     sizeof(push), push.data());
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program_.pipelines[0]);
  vkCmdDispatchIndirect(cmd, slot.control.buffer,
                        slot.control.offset +
                            RegionalWork::finalDispatchWord * 4);
  computeBarrier(cmd);
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program_.pipelines[1]);
  vkCmdDispatch(cmd, (l.bins + 63) / 64, 1, 1);
  computeBarrier(cmd);
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program_.pipelines[2]);
  vkCmdDispatchIndirect(cmd, slot.control.buffer, slot.control.offset + 12 * 4);
  computeBarrier(cmd);
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program_.pipelines[3]);
  vkCmdDispatch(cmd, (std::max(l.requests, l.bins) + 63) / 64, 1, 1);
  barrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_ACCESS_SHADER_WRITE_BIT,
          VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
          VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_INDIRECT_COMMAND_READ_BIT |
              VK_ACCESS_INDEX_READ_BIT);
}
} // namespace ovr::detail
