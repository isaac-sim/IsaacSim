// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "regional_scene.h"
#include <algorithm>
#include <charconv>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <stdexcept>
#include <string>

namespace ovr::detail {
namespace {
// At most the existing 4M command allocation (80 MiB), count words, bin words,
// and one header. Bound the optional readback independently of device limits.
constexpr VkDeviceSize readbackLimit = 128u << 20;
struct ReadbackLayout {
  VkDeviceSize counts{}, bins{}, header{}, bytes{};
  explicit ReadbackLayout(RegionalIndirect::Limits l) {
    counts = VkDeviceSize(l.commands) * sizeof(VkDrawIndexedIndirectCommand);
    bins = counts + VkDeviceSize(l.counts) * sizeof(uint32_t);
    header = bins + VkDeviceSize(l.bins) * RegionalIndirect::binWords * sizeof(uint32_t);
    bytes = header + RegionalWork::headerWords * sizeof(uint32_t);
  }
};
uint64_t setting(const char* name, uint64_t fallback) {
  const char* value = std::getenv(name);
  if (!value) return fallback;
  uint64_t result{};
  const char* end = value + std::strlen(value);
  const auto parsed = std::from_chars(value, end, result);
  if (parsed.ec != std::errc{} || parsed.ptr != end)
    throw std::invalid_argument(std::string(name) + " must be an unsigned integer");
  return result;
}
bool range(uint64_t first, uint64_t count, uint64_t capacity) {
  return first <= capacity && count <= capacity - first;
}
} // namespace

void RegionalScene::configurePrototypeProfile() {
  const char* enabled = std::getenv("OVR_PROFILE_REGIONAL_PROTOTYPES");
  profilePrototypes_ = enabled && std::strcmp(enabled, "1") == 0;
  if (!profilePrototypes_) return;
  firstPrototypeSerial_ = setting("OVR_PROFILE_REGIONAL_PROTOTYPES_FIRST_SERIAL", 1);
  prototypeInterval_ = setting("OVR_PROFILE_REGIONAL_PROTOTYPES_INTERVAL", 1);
  prototypeCount_ = setting("OVR_PROFILE_REGIONAL_PROTOTYPES_COUNT", 1);
  if (!prototypeInterval_ || !prototypeCount_ || prototypeCount_ > 64)
    throw std::invalid_argument("Regional prototype profile requires interval>0 and count in [1,64]");
}
bool RegionalScene::prototypeSample(uint64_t serial) const {
  if (!profilePrototypes_ || serial < firstPrototypeSerial_) return false;
  const auto delta = serial - firstPrototypeSerial_;
  return delta % prototypeInterval_ == 0 && delta / prototypeInterval_ < prototypeCount_;
}
void RegionalScene::preparePrototypeProfile(unsigned index, uint64_t serial,
                                            size_t instanceCount) {
  auto& s = slots_.at(index);
  s.prototypePrepared = s.prototypeRecorded = false;
  if (!s.active || prototypeUnavailable_ || !prototypeSample(serial)) return;
  const ReadbackLayout layout(s.draw);
  const auto unavailable = [&] {
    prototypeUnavailable_ = true;
    std::fprintf(stderr, "OVRREGIONALPROTOTYPES serial=%llu sampled=1 valid=0 unavailable=allocation-or-capacity bytes=%llu limit=%llu\n",
        static_cast<unsigned long long>(serial), static_cast<unsigned long long>(layout.bytes),
        static_cast<unsigned long long>(readbackLimit));
  };
  try {
    if (layout.bytes > readbackLimit ||
        !ensure(s.prototypeStatistics, layout.bytes, VK_BUFFER_USAGE_TRANSFER_DST_BIT, true)) {
      unavailable(); return;
    }
    // These immutable CPU upload records belong to THIS retained slot, not the
    // live plan, which may already describe a later geometry/material revision.
    const auto* prototypes = static_cast<const RegionalAdmission::Prototype*>(s.prototypes.mapped);
    s.prototypeRanges.clear();
    s.prototypeRanges.reserve(s.admission.prototypes);
    for (uint32_t i = 0; i < s.admission.prototypes; ++i) {
      const auto& d = prototypes[i].draw;
      s.prototypeRanges.push_back({d.firstSourceIndex, d.sourceIndexCount,
                                   d.originalFirstIndex, d.originalIndexCount});
    }
    std::sort(s.prototypeRanges.begin(), s.prototypeRanges.end(),
        [](const auto& a, const auto& b) { return a.first < b.first; });
  } catch (const std::bad_alloc&) { unavailable(); return; }
  s.prototypeSerial = serial;
  s.prototypeInstanceCount = instanceCount;
  s.prototypePrepared = true;
}
void RegionalScene::recordPrototypeProfile(VkCommandBuffer cmd, unsigned index,
                                           uint64_t serial) {
  auto& s = slots_.at(index);
  if (!s.active || !s.prototypePrepared || s.prototypeSerial != serial) return;
  if (!s.finalized || s.prototypeRecorded)
    throw std::logic_error("Regional prototype profile must follow final raster work once");
  const ReadbackLayout layout(s.draw);
  VkMemoryBarrier barrier{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
  barrier.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT | VK_ACCESS_TRANSFER_WRITE_BIT;
  barrier.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
  vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_TRANSFER_BIT,
      VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 1, &barrier, 0, nullptr, 0, nullptr);
  const auto copy = [&](VkBuffer source, VkDeviceSize offset, VkDeviceSize bytes) {
    const VkBufferCopy region{0, offset, bytes};
    vkCmdCopyBuffer(cmd, source, s.prototypeStatistics.buffer.buffer, 1, &region);
  };
  copy(s.commands.buffer.buffer, 0, layout.counts);
  copy(s.counts.buffer.buffer, layout.counts, layout.bins - layout.counts);
  copy(s.bins.buffer.buffer, layout.bins, layout.header - layout.bins);
  copy(s.control.buffer.buffer, layout.header, layout.bytes - layout.header);
  barrier.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
  barrier.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
  vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_HOST_BIT,
      0, 1, &barrier, 0, nullptr, 0, nullptr);
  s.prototypeRecorded = true;
}
void RegionalScene::reportPrototypeProfile(unsigned index, uint64_t serial) const try {
  const auto& s = slots_.at(index);
  if (!s.active || !s.prototypeRecorded || s.prototypeSerial != serial) return;
  const ReadbackLayout layout(s.draw);
  const auto* bytes = static_cast<const unsigned char*>(s.prototypeStatistics.mapped);
  const auto* commands = reinterpret_cast<const VkDrawIndexedIndirectCommand*>(bytes);
  const auto* counts = reinterpret_cast<const uint32_t*>(bytes + layout.counts);
  const auto* bins = reinterpret_cast<const uint32_t*>(bytes + layout.bins);
  const auto* header = reinterpret_cast<const uint32_t*>(bytes + layout.header);
  struct Total { uint64_t commands{}, indices{}; };
  std::map<std::pair<uint32_t,uint32_t>,Total> totals;
  uint64_t submitted = 0, indices = 0, expectedIndices = 0, invalid = 0;
  const bool boundedIndices = uint64_t(header[3]) * 384 <= UINT32_MAX;
  invalid += s.slices.size() != s.draw.bins;
  invalid += header[RegionalWork::actualRequestCountWord] > s.work.requests;
  for (size_t i = 0; i < s.prototypeRanges.size(); ++i) {
    const auto& r = s.prototypeRanges[i];
    invalid += !r.count || !r.originalCount ||
        !range(r.first, r.count, uint64_t(UINT32_MAX) + 1);
    if (i) invalid += uint64_t(s.prototypeRanges[i-1].first) + s.prototypeRanges[i-1].count > r.first;
  }
  for (size_t i = 0; i < s.slices.size(); ++i) {
    if (i >= s.draw.bins) break;
    const auto& slice = s.slices[i];
    const auto* bin = bins + i * RegionalIndirect::binWords;
    if (!range(slice.first, slice.capacity, s.draw.commands) ||
        !range(slice.firstCount, slice.countCount, s.draw.counts) || bin[2] > slice.capacity) {
      ++invalid; continue;
    }
    invalid += bin[2] != ((bin[1] || header[15]) ? 0u : bin[0]);
    uint64_t remaining = bin[2], copiedCount = 0, binIndices = 0;
    for (uint32_t j = 0; j < slice.countCount; ++j) {
      const auto count = counts[slice.firstCount+j];
      invalid += count != std::min<uint64_t>(remaining, s.draw.maxDraws);
      copiedCount += count;
      remaining -= std::min<uint64_t>(remaining, s.draw.maxDraws);
    }
    if (remaining || copiedCount != bin[2]) ++invalid;
    submitted += bin[2];
    if (bin[2]) expectedIndices += bin[3];
    for (uint32_t j = 0; j < bin[2]; ++j) {
      const auto& c = commands[slice.first+j];
      if (!c.indexCount || c.indexCount % 3 || c.instanceCount != 1 ||
          c.vertexOffset != 0 || c.firstInstance >= s.prototypeInstanceCount) {
        ++invalid; continue;
      }
      auto it = std::upper_bound(s.prototypeRanges.begin(), s.prototypeRanges.end(), c.firstIndex,
          [](uint32_t first, const PrototypeRange& r) { return first < r.first; });
      if (it == s.prototypeRanges.begin()) { ++invalid; continue; }
      --it;
      if (c.firstIndex < it->first || !range(c.firstIndex-it->first, c.indexCount, it->count)) {
        ++invalid; continue;
      }
      const uint64_t count = uint64_t(c.indexCount) * c.instanceCount;
      auto& total = totals[{it->originalFirst,it->originalCount}];
      ++total.commands; total.indices += count;
      indices += count; binIndices += count;
    }
    if (bin[2] && binIndices != bin[3]) ++invalid;
  }
  invalid += !boundedIndices && submitted != 0;
  const bool valid = !invalid && indices == expectedIndices && indices % 3 == 0;
  std::fprintf(stderr, "OVRREGIONALPROTOTYPES serial=%llu sampled=1 valid=%u scope=regional-only ordinary=unattributed padding=included ranges=%zu commands=%llu indices=%llu triangles=%llu raster-indices=%llu invalid=%llu readback-bytes=%llu\n",
      static_cast<unsigned long long>(serial), unsigned(valid), totals.size(),
      static_cast<unsigned long long>(submitted), static_cast<unsigned long long>(indices),
      static_cast<unsigned long long>(indices/3), static_cast<unsigned long long>(expectedIndices),
      static_cast<unsigned long long>(invalid), static_cast<unsigned long long>(layout.bytes));
  // Emit every nonempty source range; do not truncate the tail of the budget.
  for (const auto& [key, total] : totals)
    std::fprintf(stderr, "OVRREGIONALPROTOTYPE serial=%llu first-index=%u index-count=%u commands=%llu indices=%llu triangles=%llu\n",
        static_cast<unsigned long long>(serial), key.first, key.second,
        static_cast<unsigned long long>(total.commands), static_cast<unsigned long long>(total.indices),
        static_cast<unsigned long long>(total.indices/3));
} catch (const std::bad_alloc&) {
  std::fprintf(stderr, "OVRREGIONALPROTOTYPES serial=%llu sampled=1 valid=0 unavailable=host-allocation\n",
      static_cast<unsigned long long>(serial));
}
} // namespace ovr::detail
