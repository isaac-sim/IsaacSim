// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "view_cache.h"
#include "coverage_view_cache_comp.h"
#include <algorithm>
#include <bit>
#include <stdexcept>

namespace ovr::detail {
namespace {
void barrier(VkCommandBuffer cmd, VkPipelineStageFlags from,
             VkAccessFlags writes, VkPipelineStageFlags to, VkAccessFlags reads) {
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
  b.srcAccessMask = writes;
  b.dstAccessMask = reads;
  vkCmdPipelineBarrier(cmd, from, to, 0, 1, &b, 0, nullptr, 0, nullptr);
}
} // namespace
std::array<VkDeviceSize, CoverageViewCache::BindingCount>
CoverageViewCache::bufferBytes(Limits l) {
  if (l.requests > (1u << 20) || !l.slots || l.slots > maxSlots ||
      !std::has_single_bit(l.buckets) || l.buckets > maxBuckets ||
      l.budget > maxBudget || !l.epoch)
    throw std::invalid_argument("Invalid coverage view cache limits");
  return {VkDeviceSize(std::max(1u, l.requests)) * sizeof(Request),
          VkDeviceSize(l.slots) * sizeof(Entry),
          VkDeviceSize(headerWords + 4 * l.slots + 4 * l.buckets + residentBuckets) * 4,
          VkDeviceSize(std::max(1u, l.budget)) * sizeof(Job),
          VkDeviceSize(std::max(1u, l.budget)) * 4,
          VkDeviceSize(std::max(1u, l.requests)) * sizeof(Result)};
}
CoverageViewCache::CoverageViewCache(VkPhysicalDevice physical, VkDevice device, VkPipelineCache cache)
    : device_(device), program_(physical, device, coverage_view_cache_comp_spv,
                               6, sizeof(Limits), BindingCount, cache) {}
void CoverageViewCache::prepare(
    unsigned frame,
    const std::array<VkDescriptorBufferInfo, BindingCount> &buffers, Limits l) {
  if (activeCommand_)
    throw std::logic_error("Coverage cache transaction still recording");
  auto &slot = slots_.at(frame);
  slot.ready = false;
  const auto bytes = bufferBytes(l);
  if ((l.requests + 63) / 64 > program_.limits.maxComputeWorkGroupCount[0])
    throw std::invalid_argument("Coverage request dispatch exceeds device limits");
  for (unsigned i = 0; i < BindingCount; ++i) {
    const auto &b = buffers[i];
    if (!b.buffer || b.range < bytes[i] ||
        b.range > program_.limits.maxStorageBufferRange ||
        b.offset % 4 || b.offset % program_.limits.minStorageBufferOffsetAlignment ||
        b.offset > UINT64_MAX - b.range)
      throw std::invalid_argument("Invalid coverage cache buffer");
    for (unsigned j = 0; j < i; ++j)
      if (b.buffer == buffers[j].buffer &&
          b.offset < buffers[j].offset + buffers[j].range &&
          buffers[j].offset < b.offset + b.range)
        throw std::invalid_argument("Aliased coverage cache buffers");
  }
  std::array<VkWriteDescriptorSet, BindingCount> writes{};
  for (unsigned i = 0; i < BindingCount; ++i) {
    writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    writes[i].dstSet = program_.sets[frame];
    writes[i].dstBinding = i;
    writes[i].descriptorCount = 1;
    writes[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    writes[i].pBufferInfo = &buffers[i];
  }
  vkUpdateDescriptorSets(device_, BindingCount, writes.data(), 0, nullptr);
  slot = {buffers, l, true};
}
void CoverageViewCache::recordReset(VkCommandBuffer cmd, unsigned frame) const {
  const auto &s = slots_.at(frame);
  if (!cmd || !s.ready || activeCommand_)
    throw std::logic_error("Invalid coverage cache reset order");
  barrier(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
          VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_WRITE_BIT);
  const auto &b = s.buffers[Entries];
  vkCmdFillBuffer(cmd, b.buffer, b.offset, bufferBytes(s.limits)[Entries], 0);
  barrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_WRITE_BIT,
          VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
          VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT);
}
void CoverageViewCache::dispatch(VkCommandBuffer cmd, unsigned frame,
                                unsigned phase, uint32_t groups) const {
  if (!groups)
    return;
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program_.pipelines[phase]);
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program_.layout,
                          0, 1, &program_.sets[frame], 0, nullptr);
  vkCmdPushConstants(cmd, program_.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                     sizeof(Limits), &slots_[frame].limits);
  vkCmdDispatch(cmd, groups, 1, 1);
  barrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_ACCESS_SHADER_WRITE_BIT,
          VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
          VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT);
}
void CoverageViewCache::recordAcquire(VkCommandBuffer cmd, unsigned frame) {
  const auto &s = slots_.at(frame);
  if (!cmd || !s.ready || activeCommand_)
    throw std::logic_error("Invalid coverage cache acquire order");
  const auto bytes = bufferBytes(s.limits);
  barrier(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
          VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_WRITE_BIT);
  for (auto binding : {Jobs, Completions}) {
    const auto &b = s.buffers[binding];
    vkCmdFillBuffer(cmd, b.buffer, b.offset, bytes[binding], 0);
  }
  const auto &scratch = s.buffers[Scratch];
  vkCmdFillBuffer(cmd, scratch.buffer, scratch.offset,
                  VkDeviceSize(headerWords + s.limits.slots) * 4, 0);
  vkCmdFillBuffer(cmd, scratch.buffer,
                  scratch.offset + VkDeviceSize(headerWords + s.limits.slots) * 4,
                  VkDeviceSize(2 * s.limits.buckets + s.limits.slots + residentBuckets) * 4, UINT32_MAX);
  vkCmdFillBuffer(cmd, scratch.buffer,
                  scratch.offset + VkDeviceSize(headerWords + 2 * s.limits.slots +
                      2 * s.limits.buckets + residentBuckets) * 4,
                  VkDeviceSize(2 * (s.limits.slots + s.limits.buckets)) * 4, 0);
  barrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_ACCESS_TRANSFER_WRITE_BIT,
          VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
          VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT);
  dispatch(cmd, frame, 0, (s.limits.slots + 63) / 64);
  dispatch(cmd, frame, 1, (s.limits.requests + 63) / 64);
  dispatch(cmd, frame, 5, (s.limits.requests + 63) / 64);
  dispatch(cmd, frame, 2, 1);
  barrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_ACCESS_SHADER_WRITE_BIT,
          VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
          VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT);
  activeCommand_ = cmd;
  activeFrame_ = frame;
}
void CoverageViewCache::recordResolve(VkCommandBuffer cmd, unsigned frame) {
  if (!activeCommand_ || cmd != activeCommand_ || frame != activeFrame_)
    throw std::logic_error("Invalid coverage cache resolve order");
  const auto &s = slots_[frame];
  barrier(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_ACCESS_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
          VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT);
  dispatch(cmd, frame, 3, (s.limits.budget + 63) / 64);
  dispatch(cmd, frame, 4, (s.limits.requests + 63) / 64);
  barrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_ACCESS_SHADER_WRITE_BIT,
          VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_ACCESS_MEMORY_READ_BIT);
  discard();
}
void CoverageViewCache::discard() noexcept { activeCommand_ = VK_NULL_HANDLE; }
} // namespace ovr::detail
