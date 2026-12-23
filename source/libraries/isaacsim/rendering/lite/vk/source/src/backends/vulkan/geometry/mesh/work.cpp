// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "work.h"
#include "../regional_indirect.h"
#include "../regional_work.h"
#include "regional_mesh_work_comp.h"
#include <algorithm>
#include <stdexcept>

namespace ovr::detail {
namespace {
void barrier(VkCommandBuffer cmd, VkPipelineStageFlags from,
             VkAccessFlags writes, VkPipelineStageFlags to,
             VkAccessFlags reads) {
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
  b.srcAccessMask = writes;
  b.dstAccessMask = reads;
  vkCmdPipelineBarrier(cmd, from, to, 0, 1, &b, 0, nullptr, 0, nullptr);
}
} // namespace
std::vector<RegionalMeshWork::Bin>
RegionalMeshWork::partition(std::span<const uint64_t> potential,
                            uint32_t capacity, uint32_t maxGroups) {
  if (potential.empty() ||
      potential.size() > RegionalIndirect::maxSourceRecords * 3ull ||
      !capacity || capacity > (4u << 20) || !maxGroups)
    throw std::invalid_argument("Invalid mesh work partition");
  std::vector<uint64_t> active;
  for (auto n : potential)
    if (n)
      active.push_back(std::min<uint64_t>(n, capacity));
  std::vector<Bin> result(potential.size());
  if (active.empty())
    return result;
  const auto slices = RegionalIndirect::partition(active, capacity, maxGroups);
  size_t next = 0;
  for (size_t i = 0; i < potential.size(); ++i)
    if (potential[i]) {
      const auto &s = slices[next++];
      result[i] = {s.first, s.capacity, s.firstCount, s.countCount};
    }
  return result;
}
std::array<VkDeviceSize, 3> RegionalMeshWork::scratchBytes(Limits l) {
  if (!l.requests || l.requests > (1u << 20) || !l.bins ||
      l.bins > RegionalIndirect::maxSourceRecords * 3u || !l.maskWords ||
      l.maskWords > (4u << 20) || !l.pairCapacity ||
      l.pairCapacity > (4u << 20) || !l.dispatchCapacity ||
      l.dispatchCapacity > l.pairCapacity || !l.indexedCountCapacity ||
      l.indexedCountCapacity > (4u << 20) || !l.maxGroups)
    throw std::invalid_argument("Invalid mesh work limits");
  return {(VkDeviceSize(headerWords) + VkDeviceSize(l.bins) * binWords) * 4,
          VkDeviceSize(l.pairCapacity) * 8,
          VkDeviceSize(l.dispatchCapacity) * 12};
}
RegionalMeshWork::RegionalMeshWork(VkPhysicalDevice physical, VkDevice device)
    : device_(device),
      program_(physical, device, regional_mesh_work_comp_spv, 2, 48) {}
void RegionalMeshWork::prepare(
    unsigned slot,
    const std::array<VkDescriptorBufferInfo, BindingCount> &buffers, Limits l,
    std::span<const Bin> bins) {
  auto &s = slots_.at(slot);
  s.ready = false;
  const auto bytes = scratchBytes(l);
  if (bins.size() != l.bins ||
      (l.bins + 63) / 64 > program_.limits.maxComputeWorkGroupCount[0])
    throw std::invalid_argument("Mesh work bins exceed device limits");
  uint64_t pairEnd = 0, dispatchEnd = 0;
  for (const auto &bin : bins) {
    if (!bin.pairCapacity) {
      if (bin.dispatchCapacity)
        throw std::invalid_argument("Disabled mesh bin has dispatches");
      continue;
    }
    const auto dispatches =
        (uint64_t(bin.pairCapacity) + l.maxGroups - 1) / l.maxGroups;
    if (bin.firstPair < pairEnd || bin.firstDispatch < dispatchEnd ||
        uint64_t(bin.firstPair) + bin.pairCapacity > l.pairCapacity ||
        uint64_t(bin.firstDispatch) + bin.dispatchCapacity >
            l.dispatchCapacity ||
        bin.dispatchCapacity != dispatches)
      throw std::invalid_argument("Overlapping or incomplete mesh bin spans");
    pairEnd = uint64_t(bin.firstPair) + bin.pairCapacity;
    dispatchEnd = uint64_t(bin.firstDispatch) + bin.dispatchCapacity;
  }
  const std::array<VkDeviceSize, BindingCount> minimum{
      VkDeviceSize(l.requests) * sizeof(RegionalDraw::Request),
      VkDeviceSize(RegionalWork::headerWords +
                   l.requests * (l.transformClasses ? 2u : 1u) + l.maskWords) *
          4,
      (VkDeviceSize(l.bins) + l.requests) * 16,
      VkDeviceSize(l.bins) * sizeof(Bin),
      bytes[0],
      bytes[1],
      bytes[2],
      VkDeviceSize(l.indexedCountCapacity) * 4};
  for (unsigned i = 0; i < BindingCount; ++i) {
    const auto &b = buffers[i];
    if (!b.buffer || b.range < minimum[i] ||
        b.range > program_.limits.maxStorageBufferRange ||
        b.offset % program_.limits.minStorageBufferOffsetAlignment ||
        b.offset > UINT64_MAX - b.range)
      throw std::invalid_argument("Invalid mesh work buffer");
    for (unsigned j = 0; j < i; ++j)
      if ((i >= Statistics || j >= Statistics) &&
          b.buffer == buffers[j].buffer &&
          b.offset < buffers[j].offset + buffers[j].range &&
          buffers[j].offset < b.offset + b.range)
        throw std::invalid_argument("Aliased mesh work buffers");
  }
  std::array<VkWriteDescriptorSet, BindingCount> writes{};
  for (uint32_t i = 0; i < BindingCount; ++i) {
    writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    writes[i].dstSet = program_.sets[slot];
    writes[i].dstBinding = i;
    writes[i].descriptorCount = 1;
    writes[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    writes[i].pBufferInfo = &buffers[i];
  }
  vkUpdateDescriptorSets(device_, BindingCount, writes.data(), 0, nullptr);
  s = {buffers[Control], buffers[Statistics], buffers[Dispatches], l, true};
}
void RegionalMeshWork::record(VkCommandBuffer cmd, unsigned slot) const {
  const auto &s = slots_.at(slot);
  if (!s.ready)
    throw std::logic_error("Unprepared mesh work slot");
  const auto l = s.limits;
  const auto bytes = scratchBytes(l);
  barrier(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
          VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_TRANSFER_BIT |
              VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT |
              VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT,
          VK_ACCESS_TRANSFER_WRITE_BIT | VK_ACCESS_SHADER_READ_BIT |
              VK_ACCESS_SHADER_WRITE_BIT | VK_ACCESS_INDIRECT_COMMAND_READ_BIT);
  vkCmdFillBuffer(cmd, s.statistics.buffer, s.statistics.offset, bytes[0], 0);
  vkCmdFillBuffer(cmd, s.dispatches.buffer, s.dispatches.offset, bytes[2], 0);
  barrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_WRITE_BIT,
          VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
          VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT);
  const uint32_t push[]{l.requests,
                        l.bins,
                        l.maskWords,
                        l.pairCapacity,
                        l.dispatchCapacity,
                        l.indexedCountCapacity,
                        l.maxGroups,
                        uint32_t(l.transformClasses),
                        uint32_t(l.gpuRequestCount),
                        0,
                        0,
                        0};
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program_.layout,
                          0, 1, &program_.sets[slot], 0, nullptr);
  vkCmdPushConstants(cmd, program_.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                     sizeof(push), push);
  for (unsigned phase = 0; phase < 2; ++phase) {
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                      program_.pipelines[phase]);
    if (phase == 0 && l.gpuRequestCount)
      vkCmdDispatchIndirect(cmd, s.control.buffer,
                            s.control.offset +
                                RegionalWork::finalDispatchWord * 4);
    else
      vkCmdDispatch(cmd,
                    phase == 0
                        ? std::min(l.requests,
                                   program_.limits.maxComputeWorkGroupCount[0])
                        : (l.bins + 63) / 64,
                    1, 1);
    barrier(cmd,
            VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT |
                VK_PIPELINE_STAGE_TRANSFER_BIT,
            VK_ACCESS_SHADER_WRITE_BIT | VK_ACCESS_TRANSFER_WRITE_BIT,
            phase == 0 ? VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT
                       : VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
            VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT |
                (phase == 0 ? 0 : VK_ACCESS_INDIRECT_COMMAND_READ_BIT));
  }
}
} // namespace ovr::detail
