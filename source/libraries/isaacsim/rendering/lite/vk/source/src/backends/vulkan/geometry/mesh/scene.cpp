// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "scene.h"
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <numeric>
namespace ovr::detail {
RegionalMeshScene::RegionalMeshScene(VkPhysicalDevice physical, VkDevice device,
                                     RegionalScene &source, uint32_t maxGroups,
                                     bool profile)
    : source_(source), work_(physical, device), maxGroups_(maxGroups),
      profile_(profile) {}
bool RegionalMeshScene::prepare(unsigned index, bool enabled) {
  auto &s = slots_.at(index);
  s.active = s.recorded = false;
  const auto &input = source_.slots_.at(index);
  if (!enabled || !input.active)
    return false;
  try {
    if (s.revision != input.revision || s.classified != input.classified) {
      std::vector<uint64_t> potential(input.batches.size());
      const auto *prototypes =
          static_cast<const RegionalAdmission::Prototype *>(
              input.prototypes.mapped);
      for (const auto &c : input.candidateRecords)
        for (uint32_t v = 0; v < c.variants; ++v)
          potential[c.bin + v] += prototypes[c.prototype].work.clusterCount;
      const auto maximum = std::min<uint64_t>(4u << 20, source_.maxRange_ / 12);
      const auto total =
          std::accumulate(potential.begin(), potential.end(), uint64_t{});
      const auto capacity = uint32_t(std::min(total, maximum));
      if (!capacity || potential.size() > capacity)
        return false;
      auto bins = RegionalMeshWork::partition(potential, capacity, maxGroups_);
      const auto &last = bins.back();
      RegionalMeshWork::Limits limits{input.work.requests,
                                      input.draw.bins,
                                      input.work.maskWords,
                                      last.firstPair + last.pairCapacity,
                                      last.firstDispatch +
                                          last.dispatchCapacity,
                                      input.draw.counts,
                                      maxGroups_,
                                      input.classified,
                                      true};
      const auto bytes = RegionalMeshWork::scratchBytes(limits);
      if (bytes[0] > source_.maxRange_)
        return false;
      const auto indirect = VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT |
                            VK_BUFFER_USAGE_TRANSFER_DST_BIT;
      if (!source_.ensure(s.table, bins.size() * sizeof(bins[0]), 0, true) ||
          !source_.ensure(s.statistics, bytes[0],
                          VK_BUFFER_USAGE_TRANSFER_DST_BIT |
                              VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                          false) ||
          !source_.ensure(s.pairs, bytes[1], 0, false) ||
          !source_.ensure(s.dispatches, bytes[2], indirect, false) ||
          !source_.ensure(s.counts,
                          VkDeviceSize(limits.indexedCountCapacity) * 4,
                          indirect, false) ||
          (profile_ &&
           !source_.ensure(s.readback, bytes[0],
                           VK_BUFFER_USAGE_TRANSFER_DST_BIT, true))) {
        if (!allocationReported_)
          std::fprintf(stderr, "OVRMESH unavailable=work-allocation; retaining "
                               "indexed rendering\n");
        allocationReported_ = true;
        return false;
      }
      std::memcpy(s.table.mapped, bins.data(), bins.size() * sizeof(bins[0]));
      s.bins = std::move(bins);
      s.limits = limits;
      s.revision = input.revision;
      s.classified = input.classified;
      ++s.generation;
    }
    work_.prepare(index,
                  {input.drawRequests.buffer, input.control.buffer,
                   input.specifications.buffer, s.table.buffer,
                   s.statistics.buffer, s.pairs.buffer, s.dispatches.buffer,
                   s.counts.buffer},
                  s.limits, s.bins);
    s.active = true;
    return true;
  } catch (const std::bad_alloc &) {
    return false;
  }
}
void RegionalMeshScene::record(VkCommandBuffer cmd, unsigned index) {
  auto &s = slots_.at(index);
  const auto &input = source_.slots_.at(index);
  if (!s.active)
    return;
  if (!input.finalized || s.recorded)
    throw std::logic_error("Invalid mesh color work generation order");
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
  b.srcAccessMask = VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT;
  b.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT | VK_ACCESS_TRANSFER_WRITE_BIT;
  vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
                       VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 1, &b, 0, nullptr, 0,
                       nullptr);
  const VkBufferCopy counts{0, 0,
                            VkDeviceSize(s.limits.indexedCountCapacity) * 4};
  vkCmdCopyBuffer(cmd, input.counts.buffer.buffer, s.counts.buffer.buffer, 1,
                  &counts);
  work_.record(cmd, index);
  if (profile_) {
    b.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT | VK_ACCESS_TRANSFER_WRITE_BIT;
    b.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
    vkCmdPipelineBarrier(
        cmd,
        VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_TRANSFER_BIT,
        VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 1, &b, 0, nullptr, 0, nullptr);
    const VkBufferCopy stats{0, 0, RegionalMeshWork::scratchBytes(s.limits)[0]};
    vkCmdCopyBuffer(cmd, s.statistics.buffer.buffer, s.readback.buffer.buffer,
                    1, &stats);
    b.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    b.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT,
                         VK_PIPELINE_STAGE_HOST_BIT, 0, 1, &b, 0, nullptr, 0,
                         nullptr);
  }
  s.recorded = true;
}
void RegionalMeshScene::report(unsigned index, uint64_t serial) const {
  const auto &s = slots_.at(index);
  if (!profile_ || !s.active)
    return;
  const auto *stats = static_cast<const uint32_t *>(s.readback.mapped);
  uint64_t selected = 0, emitted = 0, dispatches = 0, failed = 0;
  for (uint32_t i = 0; i < s.limits.bins; ++i) {
    const auto *bin =
        stats + RegionalMeshWork::headerWords + i * RegionalMeshWork::binWords;
    selected += bin[0];
    failed += bin[1] != 0;
    emitted += bin[2];
    dispatches += bin[3];
  }
  std::fprintf(
      stderr,
      "OVRMESHWORK serial=%llu selected-clusters=%llu emitted-clusters=%llu "
      "fallback-bins=%llu dispatches=%llu generation=%llu reused=%u\n",
      static_cast<unsigned long long>(serial),
      static_cast<unsigned long long>(selected),
      static_cast<unsigned long long>(emitted),
      static_cast<unsigned long long>(failed),
      static_cast<unsigned long long>(dispatches),
      static_cast<unsigned long long>(s.generation), unsigned(!s.recorded));
}
} // namespace ovr::detail
