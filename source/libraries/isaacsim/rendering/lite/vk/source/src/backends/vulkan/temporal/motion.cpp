// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "motion.h"
#include "motion_prepare_comp.h"
#include <algorithm>
#include <cstring>

namespace ovr::detail {
GpuMotionPreparation::GpuMotionPreparation(VkPhysicalDevice physical,
                                           VkDevice device,
                                           VkPipelineCache cache,
                                           AllocateGeometry allocate)
    : device_(device), allocate_(std::move(allocate)),
      program_(physical, device, motion_prepare_comp_spv, 1, 16, 5, cache) {
  retired_.reserve(slots_.size() + 1);
}

void GpuMotionPreparation::prepare(
    unsigned index, const GpuMotionHistory &history,
    std::span<const uint64_t> keys, const std::array<float, 16> &camera,
    std::array<uint32_t, 4> extentGeometry, uint32_t count, bool reset,
    VkDescriptorBufferInfo instances, VkDescriptorBufferInfo output) {
  auto matches = MotionKeys::prepare(count, keys, history.topology);
  auto &s = slots_.at(index);
  s.ready = s.recorded = false;
  const VkDeviceSize worldBytes =
      std::max<VkDeviceSize>(64, VkDeviceSize(count) * 64);
  const VkDeviceSize parameterBytes =
      sizeof(Parameters) + std::max<VkDeviceSize>(4, VkDeviceSize(count) * 4);
  const VkDeviceSize outputBytes = 80 + VkDeviceSize(count) * 80;
  auto valid = [&](VkDescriptorBufferInfo b, VkDeviceSize bytes) {
    return b.buffer && b.range >= bytes && b.range &&
           b.range <= program_.limits.maxStorageBufferRange &&
           b.offset % program_.limits.minStorageBufferOffsetAlignment == 0;
  };
  if (worldBytes > program_.limits.maxStorageBufferRange ||
      parameterBytes > program_.limits.maxStorageBufferRange ||
      outputBytes > program_.limits.maxStorageBufferRange ||
      !valid(instances, VkDeviceSize(count) * 64) ||
      !valid(output, outputBytes) ||
      (history.worlds.owner &&
       !valid(history.worlds.buffer, VkDeviceSize(history.count) * 64)))
    throw std::invalid_argument("Motion preparation buffer range");
  // Release retired readers before checking whether this generation is
  // reusable.
  s.previous.clear();
  if (s.next.worlds.owner)
    retired_.push_back(std::move(s.next.worlds));
  s.next.clear();
  GeometryAllocation reusable;
  const auto found =
      std::find_if(retired_.begin(), retired_.end(), [&](const auto &a) {
        return a.owner.use_count() == 1 && a.buffer.range >= worldBytes;
      });
  if (found != retired_.end()) {
    reusable = std::move(*found);
    retired_.erase(found);
  }
  // Free unmatched retired storage; external saved views continue to own
  // their generations. Never retain an unbounded duplicate view cache here.
  std::erase_if(retired_,
                [](const auto &a) { return a.owner.use_count() == 1; });
  while (retired_.size() > slots_.size())
    retired_.erase(retired_.begin());
  if (!reusable.owner)
    reusable = allocate_(worldBytes, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, false);
  if (!reusable.owner || !reusable.buffer.buffer)
    throw std::bad_alloc();
  if (!s.parameters.owner || s.parameters.buffer.range < parameterBytes) {
    s.parameters =
        allocate_(parameterBytes, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true);
    s.mapping.reset();
  }
  if (!s.parameters.owner || !s.parameters.mapped)
    throw std::bad_alloc();
  s.previous = history;
  s.next = {matches.topology, std::move(reusable), camera, count};
  const Parameters params{
      camera,
      history.camera,
      extentGeometry,
      {count, history.count, uint32_t(!reset && history.worlds.owner), 0}};
  std::memcpy(s.parameters.mapped, &params, sizeof(params));
  if (s.mapping != matches.previous) {
    if (count)
      std::memcpy(static_cast<char *>(s.parameters.mapped) + sizeof(params),
                  matches.previous->data(), size_t(count) * 4);
    s.mapping = std::move(matches.previous);
  }
  auto current = s.next.worlds.buffer;
  current.range = worldBytes;
  auto previous = history.worlds.owner ? history.worlds.buffer : current;
  auto parameters = s.parameters.buffer;
  parameters.range = parameterBytes;
  const std::array<VkDescriptorBufferInfo, 5> buffers{
      instances, previous, current, output, parameters};
  std::array<VkWriteDescriptorSet, 5> writes{};
  for (uint32_t i = 0; i < writes.size(); ++i) {
    writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    writes[i].dstSet = program_.sets[index];
    writes[i].dstBinding = i;
    writes[i].descriptorCount = 1;
    writes[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    writes[i].pBufferInfo = &buffers[i];
  }
  vkUpdateDescriptorSets(device_, uint32_t(writes.size()), writes.data(), 0,
                         nullptr);
  s.count = count;
  s.ready = true;
}

void GpuMotionPreparation::record(VkCommandBuffer cmd, unsigned index) {
  auto &s = slots_.at(index);
  if (!s.ready || s.recorded)
    throw std::logic_error("Motion preparation record order");
  VkMemoryBarrier barrier{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
  barrier.srcAccessMask = VK_ACCESS_MEMORY_READ_BIT |
                          VK_ACCESS_MEMORY_WRITE_BIT | VK_ACCESS_HOST_WRITE_BIT;
  barrier.dstAccessMask =
      VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT;
  vkCmdPipelineBarrier(
      cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT | VK_PIPELINE_STAGE_HOST_BIT,
      VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, 0, 1, &barrier, 0, nullptr, 0,
      nullptr);
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program_.pipelines[0]);
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program_.layout,
                          0, 1, &program_.sets[index], 0, nullptr);
  // Two-dimensional dispatch keeps large scenes within the portable per-axis
  // group limit, without one dispatch per chunk or CPU per-instance work.
  const uint32_t groups = std::max(1u, uint32_t((uint64_t(s.count) + 63) / 64));
  const uint32_t x =
      std::min(groups, program_.limits.maxComputeWorkGroupCount[0]);
  const std::array<uint32_t, 4> push{x, 0, 0, 0};
  vkCmdPushConstants(cmd, program_.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                     sizeof(push), push.data());
  vkCmdDispatch(cmd, x, (groups + x - 1) / x, 1);
  barrier.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
  barrier.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
  vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                       VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT |
                           VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                       0, 1, &barrier, 0, nullptr, 0, nullptr);
  s.recorded = true;
}
} // namespace ovr::detail
