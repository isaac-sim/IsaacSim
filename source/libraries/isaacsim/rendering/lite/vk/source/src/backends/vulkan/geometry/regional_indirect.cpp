// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "regional_indirect.h"
#include "regional_indirect_comp.h"
#include "regional_indirect_masks_comp.h"
#include "regional_work.h"
#include <algorithm>
#include <numeric>
#include <ovr/geometry_regional_lod.h>
#include <stdexcept>
namespace ovr::detail {
namespace {
void barrier(VkCommandBuffer cmd, VkPipelineStageFlags src, VkAccessFlags sa,
             VkPipelineStageFlags dst, VkAccessFlags da) {
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
  b.srcAccessMask = sa;
  b.dstAccessMask = da;
  vkCmdPipelineBarrier(cmd, src, dst, 0, 1, &b, 0, nullptr, 0, nullptr);
}
} // namespace
std::vector<RegionalIndirect::Bin>
RegionalIndirect::partition(std::span<const uint64_t> potential,
                            uint32_t capacity, uint32_t maxDraws) {
  if (potential.empty() || potential.size() > capacity || !maxDraws ||
      capacity > (4u << 20))
    throw std::invalid_argument("Invalid regional indirect partition");
  for (auto n : potential)
    if (!n || n > capacity)
      throw std::invalid_argument("Invalid regional bin potential");
  std::vector<Bin> result;
  uint64_t remaining =
      std::accumulate(potential.begin(), potential.end(), uint64_t{});
  uint32_t first = 0, count = 0;
  for (size_t i = 0; i < potential.size(); ++i) {
    // Reserve one command for each remaining bin before distributing the rest.
    const uint32_t available =
        capacity - first - uint32_t(potential.size() - i - 1);
    const uint32_t n = uint32_t(std::min(
        potential[i],
        std::max(uint64_t{1}, uint64_t(available) * potential[i] / remaining)));
    const uint32_t chunks = uint32_t((uint64_t(n) + maxDraws - 1) / maxDraws);
    result.push_back({first, n, count, chunks});
    first += n;
    count += chunks;
    remaining -= potential[i];
  }
  return result;
}
std::array<VkDeviceSize, 3> RegionalIndirect::scratchBytes(Limits l) {
  const uint64_t maxBins = uint64_t(l.gpuRequestCount ? maxSourceRecords : l.requests) *
      (l.transformClasses ? 3u : 1u);
  if (!l.requests || l.requests > (1u << 20) || !l.workCapacity ||
      l.workCapacity > (1u << 20) || !l.bins || l.bins > maxBins ||
      !l.commands || l.commands > (4u << 20) || !l.counts ||
      l.counts > l.commands || !l.maxDraws || !l.maskWords ||
      l.maskWords > (4u << 20) || (l.gpuRequestCount && !l.selectionMasks))
    throw std::invalid_argument("Invalid regional indirect limits");
  return {(VkDeviceSize(l.bins) * binWords + (l.selectionMasks ? 0u : l.maskWords)) * 4,
          VkDeviceSize(l.commands) * 20, VkDeviceSize(l.counts) * 4};
}
RegionalIndirect::RegionalIndirect(VkPhysicalDevice p, VkDevice d)
    : device_(d), physical_(p), program_(p, d, regional_indirect_comp_spv, 4, 48) {}
void RegionalIndirect::prepare(
    unsigned index,
    const std::array<VkDescriptorBufferInfo, BindingCount> &buffers, Limits l,
    uint32_t arenaIndices) {
  auto &s = slots_.at(index);
  s.ready = false;
  const auto bytes = scratchBytes(l);
  if (l.selectionMasks && !maskProgram_)
    maskProgram_ = std::make_unique<ComputeProgram>(
        physical_, device_, regional_indirect_masks_comp_spv, 3, 48);
  auto &program = l.selectionMasks ? *maskProgram_ : program_;
  if (l.maxDraws > program_.limits.maxDrawIndirectCount || !arenaIndices ||
      (std::max({l.requests, l.bins, l.selectionMasks ? 0u : l.workCapacity}) + 63) / 64 >
          program_.limits.maxComputeWorkGroupCount[0])
    throw std::invalid_argument("Regional indirect limits exceed device");
  for (const auto &b : buffers)
    if (!b.buffer || !b.range ||
        b.range > program_.limits.maxStorageBufferRange ||
        b.offset % program_.limits.minStorageBufferOffsetAlignment ||
        b.offset > UINT64_MAX - b.range)
      throw std::invalid_argument("Invalid regional indirect buffer");
  const std::array<VkDeviceSize, BindingCount> minimum{
      sizeof(geometry::LodRegionCluster),
      VkDeviceSize(l.requests) * sizeof(RegionalDraw::Request),
      VkDeviceSize(RegionalWork::headerWords + l.requests * (l.transformClasses ? 2 : 1) +
                   (l.selectionMasks ? l.maskWords : 0u)) * 4,
      l.selectionMasks ? 4 : VkDeviceSize(l.workCapacity) * 16,
      VkDeviceSize(l.bins + l.requests) * sizeof(Bin),
      bytes[0],
      bytes[1],
      bytes[2]};
  for (unsigned i = 0; i < BindingCount; ++i) {
    if (buffers[i].range < minimum[i])
      throw std::length_error("Incomplete regional indirect buffer");
    if (i == Control && buffers[i].offset % sizeof(uint32_t))
      throw std::invalid_argument("Unaligned regional indirect control buffer");
    for (unsigned j = 0; j < i; ++j)
      if ((i == Control || j == Control || i >= Statistics ||
           j >= Statistics) &&
          buffers[i].buffer == buffers[j].buffer &&
          buffers[i].offset < buffers[j].offset + buffers[j].range &&
          buffers[j].offset < buffers[i].offset + buffers[i].range)
        throw std::invalid_argument("Overlapping regional indirect buffers");
  }
  std::array<VkWriteDescriptorSet, BindingCount> writes{};
  for (uint32_t i = 0; i < BindingCount; ++i) {
    auto &w = writes[i];
    w = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet = program.sets[index];
    w.dstBinding = i;
    w.descriptorCount = 1;
    w.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    w.pBufferInfo = &buffers[i];
  }
  vkUpdateDescriptorSets(device_, BindingCount, writes.data(), 0, nullptr);
  s = {buffers[Control], buffers[Statistics], l, arenaIndices, true};
}
void RegionalIndirect::record(VkCommandBuffer cmd, unsigned index,
                              bool preserveSelectionCounts) const {
  const auto &s = slots_.at(index);
  if (!s.ready)
    throw std::logic_error("Unprepared regional indirect slot");
  const auto l = s.limits;
  if (preserveSelectionCounts && !l.selectionMasks)
    throw std::invalid_argument("Regional regeneration requires selection masks");
  const auto &program = l.selectionMasks ? *maskProgram_ : program_;
  barrier(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
          VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_WRITE_BIT);
  vkCmdFillBuffer(cmd, s.control.buffer, s.control.offset + 15 * 4, 4, 0);
  vkCmdFillBuffer(cmd, s.statistics.buffer, s.statistics.offset,
                  scratchBytes(l)[0], 0);
  barrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_WRITE_BIT,
          VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT |
              (l.gpuRequestCount ? VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT : 0),
          VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT |
              (l.gpuRequestCount ? VK_ACCESS_INDIRECT_COMMAND_READ_BIT : 0));
  const uint32_t push[]{l.requests,     l.workCapacity, l.bins,
                        l.commands,     l.counts,       l.maxDraws,
                        s.arenaIndices, l.maskWords, uint32_t(l.transformClasses),
                        uint32_t(preserveSelectionCounts), uint32_t(l.gpuRequestCount), 0};
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program.layout,
                          0, 1, &program.sets[index], 0, nullptr);
  vkCmdPushConstants(cmd, program.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                     sizeof(push), push);
  const unsigned phases = l.selectionMasks ? 3 : 4;
  for (unsigned phase = 0; phase < phases; ++phase) {
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                      program.pipelines[phase]);
    if (l.selectionMasks && phase == 0) {
      if (l.gpuRequestCount)
        vkCmdDispatchIndirect(cmd, s.control.buffer,
                              s.control.offset + RegionalWork::finalDispatchWord * 4);
      else
        vkCmdDispatch(cmd, std::min(l.requests, program.limits.maxComputeWorkGroupCount[0]), 1, 1);
    }
    else if (!l.selectionMasks && phase < 2)
      vkCmdDispatchIndirect(cmd, s.control.buffer,
                            s.control.offset +
                                RegionalWork::finalDispatchWord * 4);
    else
      vkCmdDispatch(cmd, ((phase == (l.selectionMasks ? 1u : 2u) ? l.bins : l.requests) + 63) / 64, 1, 1);
    barrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
            VK_ACCESS_SHADER_WRITE_BIT,
            phase + 1 == phases ? VK_PIPELINE_STAGE_ALL_COMMANDS_BIT
                       : (VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT |
                          VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT),
            VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT |
                VK_ACCESS_INDIRECT_COMMAND_READ_BIT);
  }
}
} // namespace ovr::detail
