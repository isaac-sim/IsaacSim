// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "regional_publication.h"
#include "regional_traversal.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace ovr::detail {
void RegionalPublication::reset(uint64_t generation,
                                VkDescriptorBufferInfo arena,
                                size_t firstByte) {
  if (generation <= generation_ || !arena.buffer || !arena.range ||
      arena.range == VK_WHOLE_SIZE || arena.offset % 4 || arena.range % 4 ||
      arena.offset > UINT64_MAX - arena.range || arena.range > SIZE_MAX ||
      firstByte % 4 || firstByte > arena.range)
    throw std::invalid_argument(
        "Invalid regional publication arena/generation");
  generation_ = generation;
  arena_ = arena;
  used_ = firstByte;
  pending_.reset();
  preparedSlot_.reset();
  slots_ = {};
}
RegionalPublication::Admission RegionalPublication::enqueue(
    uint64_t generation, uint64_t key, geometry::RegionalLod &&data,
    uint32_t sourceVertex, uint32_t sourceVertexCount, bool sourceIndices,
    bool packedIndices, bool provokingIndices) {
  if (!generation_ || generation != generation_)
    return Admission::Stale;
  if (pending_)
    return Admission::Busy;
  Published publication;
  publication.generation = generation;
  publication.key = key;
  try {
    publication.layout = geometry::planRegionalUpload(
        data, used_, size_t(arena_.range), sourceVertex, sourceVertexCount,
        sourceIndices, packedIndices, provokingIndices);
  } catch (const std::length_error &) {
    return Admission::Full;
  }
  publication.roots = data.levelCount;
  publication.traversalRounds =
      regionalTraversalRounds(data.nodes, data.levelCount, data.groups.size());
  publication.lower.fill(std::numeric_limits<float>::infinity());
  publication.upper.fill(-std::numeric_limits<float>::infinity());
  for (uint32_t i = 0; i < data.levelCount; ++i) {
    const auto &s = data.nodes[i].sphere;
    if (!std::isfinite(s[3]) || s[3] < 0)
      throw std::invalid_argument("Invalid regional root sphere");
    for (unsigned c = 0; c < 3; ++c) {
      const auto lo =
          std::nextafter(s[c] - s[3], -std::numeric_limits<float>::infinity());
      const auto hi =
          std::nextafter(s[c] + s[3], std::numeric_limits<float>::infinity());
      if (!std::isfinite(lo) || !std::isfinite(hi))
        throw std::invalid_argument("Unrepresentable regional root bounds");
      publication.lower[c] = std::min(publication.lower[c], lo);
      publication.upper[c] = std::max(publication.upper[c], hi);
    }
  }
  pending_.emplace(Pending{publication, std::move(data), 0});
  return Admission::Accepted;
}
size_t RegionalPublication::pendingBytes() const {
  if (!pending_)
    return 0;
  const auto &p = *pending_;
  return p.publication.layout.end - p.publication.layout.begin - p.cursor;
}
size_t RegionalPublication::prepare(unsigned slot,
                                    VkDescriptorBufferInfo staging,
                                    void *mapped, size_t budget) {
  auto &window = slots_.at(slot);
  if (preparedSlot_)
    throw std::logic_error(
        "Regional upload already prepared; submit or abort it first");
  if (!pending_)
    return 0;
  if (!mapped || !staging.buffer || staging.range == VK_WHOLE_SIZE ||
      staging.range < 4 || staging.offset % 4 ||
      staging.offset > UINT64_MAX - staging.range || budget < 4 ||
      (staging.buffer == arena_.buffer &&
       staging.offset < arena_.offset + arena_.range &&
       arena_.offset < staging.offset + staging.range))
    throw std::invalid_argument("Invalid regional staging range/budget");
  const auto &p = *pending_;
  const auto count = geometry::copyRegionalUpload(
      p.data, p.publication.layout, p.cursor,
      {static_cast<std::byte *>(mapped),
       size_t(std::min<VkDeviceSize>(staging.range, budget))});
  window = {staging.buffer,
            {staging.offset,
             arena_.offset + p.publication.layout.begin + p.cursor, count}};
  preparedSlot_ = slot;
  return count;
}
void RegionalPublication::record(VkCommandBuffer cmd, unsigned slot) const {
  const auto &window = slots_.at(slot);
  if (!preparedSlot_ || *preparedSlot_ != slot)
    throw std::logic_error("Regional upload slot is not prepared");
  VkBufferMemoryBarrier b{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER};
  b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
  b.buffer = arena_.buffer;
  b.offset = window.copy.dstOffset;
  b.size = window.copy.size;
  b.srcAccessMask = VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT;
  b.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
  vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
                       VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr, 1, &b, 0,
                       nullptr);
  vkCmdCopyBuffer(cmd, window.source, arena_.buffer, 1, &window.copy);
  b.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
  b.dstAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_INDEX_READ_BIT;
  vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT,
                       VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, 0, 0, nullptr, 1, &b,
                       0, nullptr);
}
std::optional<RegionalPublication::Published>
RegionalPublication::submitted(unsigned slot) {
  const auto &window = slots_.at(slot);
  if (!preparedSlot_ || *preparedSlot_ != slot)
    throw std::logic_error("Regional upload slot is not prepared");
  pending_->cursor += size_t(window.copy.size);
  preparedSlot_.reset();
  if (pendingBytes())
    return {};
  auto result = pending_->publication;
  used_ = result.layout.end;
  pending_.reset();
  return result;
}
void RegionalPublication::abort(unsigned slot) {
  (void)slots_.at(slot);
  if (!preparedSlot_ || *preparedSlot_ != slot)
    throw std::logic_error("Regional upload slot is not prepared");
  preparedSlot_.reset();
}
void RegionalPublication::discard() {
  if (preparedSlot_)
    throw std::logic_error(
        "Abort the regional upload window before discarding");
  pending_.reset();
}
} // namespace ovr::detail
