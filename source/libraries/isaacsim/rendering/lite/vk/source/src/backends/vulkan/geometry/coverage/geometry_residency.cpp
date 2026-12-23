// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "geometry_residency.h"
#include <algorithm>
#include <cstring>
#include <stdexcept>

namespace ovr::detail {
size_t CoverageGeometryResidency::Published::metadataBytes() const {
  return nodes.capacity() * sizeof(geometry::HierarchyNode) +
         sourceTriangles.capacity() * sizeof(uint32_t);
}
CoverageGeometryResidency::CoverageGeometryResidency(VkPhysicalDevice physical,
    AllocateGeometry allocate, Limits limits)
    : allocate_(std::move(allocate)), limits_(limits), queue_(limits.queue) {
  VkPhysicalDeviceProperties properties;
  vkGetPhysicalDeviceProperties(physical, &properties);
  limits_.arenaBytes = std::min<size_t>(limits_.arenaBytes, properties.limits.maxStorageBufferRange);
  limits_.arenaBytes &= ~size_t(3);
  if (!allocate_ || !limits_.arenaBytes || !limits_.uploadBytes || limits_.uploadBytes % 4 ||
      !limits_.metadataBytes || !limits_.ranges || !limits_.preparation.outputBytes ||
      limits_.preparation.outputBytes > limits_.queue.resultBytes)
    throw std::invalid_argument("Invalid aggregate geometry residency limits");
  limits_.uploadBytes = std::min(limits_.uploadBytes, limits_.arenaBytes);
  generation_ = queue_.reset();
}
CoverageGeometryResidency::~CoverageGeometryResidency() = default;
void CoverageGeometryResidency::reset(std::shared_ptr<const GeometrySources> sources) {
  generation_ = queue_.reset();
  sources_ = std::move(sources);
  entries_.clear();
  waiting_.clear();
  next_ = used_ = metadata_ = resident_ = 0;
  prioritiesChanged_ = stopped_ = false;
  pending_.reset();
  prepared_.reset();
  copy_ = {};
  ++revision_;
}
GeometryAllocation CoverageGeometryResidency::allocate(size_t bytes,
    VkBufferUsageFlags usage, bool mapped) {
  GeometryAllocation allocation;
  try { allocation = allocate_(bytes, usage, mapped); }
  catch (const std::bad_alloc&) {}
  if (!allocation.owner) {
    stopped_ = true;
    return {};
  }
  if (!allocation.buffer.buffer || allocation.buffer.offset ||
      allocation.buffer.range != bytes || (mapped && !allocation.mapped))
    throw std::invalid_argument("Invalid aggregate geometry allocation");
  return allocation;
}
CoverageGeometryResidency::Admission CoverageGeometryResidency::request(const Draw& draw) {
  if (!draw.indexCount || draw.firstIndex % 3 || draw.indexCount % 3 || !draw.instanceCount)
    return Admission::Unsupported;
  const auto id = key(draw);
  const uint64_t priority = uint64_t(draw.indexCount) * draw.instanceCount;
  if (auto found = entries_.find(id); found != entries_.end()) {
    if (priority > found->second.priority) {
      found->second.priority = priority;
      prioritiesChanged_ = true;
    }
    return Admission::Existing;
  }
  if (stopped_ || entries_.size() == limits_.ranges) return Admission::Full;
  const auto* source = sources_ ? sources_->find(draw.firstIndex, draw.indexCount) : nullptr;
  if (!source) return Admission::Unsupported;
  Entry entry;
  entry.priority = priority;
  entry.request = {generation_, id, source->owner, draw.firstIndex - source->index,
                   draw.indexCount, source->vertex, {}, {}, limits_.preparation};
  // Reserve both inventories before modifying either one.
  try {
    if (waiting_.size() == waiting_.capacity())
      waiting_.reserve(std::min(limits_.ranges, std::max(size_t(16), waiting_.size() * 2)));
    entries_.emplace(id, std::move(entry));
  } catch (const std::bad_alloc&) {
    stopped_ = true;
    return Admission::Full;
  }
  waiting_.push_back(id);
  prioritiesChanged_ = true;
  return Admission::Accepted;
}
void CoverageGeometryResidency::admit() {
  if (prioritiesChanged_) {
    std::sort(waiting_.begin() + next_, waiting_.end(), [&](auto a, auto b) {
      const auto pa = entries_.at(a).priority, pb = entries_.at(b).priority;
      return pa != pb ? pa > pb : a < b;
    });
    prioritiesChanged_ = false;
  }
  while (next_ < waiting_.size()) {
    auto& entry = entries_.at(waiting_[next_]);
    if (!stopped_) try {
      if (queue_.enqueue(entry.request) == geometry::LodQueue::Admission::Full) break;
    } catch (const std::bad_alloc&) { stopped_ = true; }
    entry.request.source.reset();
    ++next_;
  }
}
void CoverageGeometryResidency::drain() {
  // Taking a completion releases worker credits. At most one additional result
  // is retained here while its bounded windows are submitted.
  for (size_t n = 0; !pending_ && n < limits_.queue.jobs; ++n) {
    auto result = queue_.take();
    if (!result) break;
    if (stopped_ || result->generation != generation_ || result->error || !result->coverage)
      continue;
    auto& data = *result->coverage;
    const size_t bytes = data.indices.size() * sizeof(uint32_t);
    const size_t metadata = data.nodes.capacity() * sizeof(geometry::HierarchyNode) +
                            data.sourceTriangles.capacity() * sizeof(uint32_t);
    if (bytes > limits_.arenaBytes - used_ || metadata > limits_.metadataBytes - metadata_) {
      // Append-only storage is full; don't keep burning preparation work.
      // Complete published ranges and every original draw remain available.
      stopped_ = true;
      continue;
    }
    if (!bytes || data.nodes.empty()) continue;
    if (!arena_.owner) {
      arena_ = allocate(limits_.arenaBytes, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
          VK_BUFFER_USAGE_INDEX_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT, false);
      if (!arena_.owner) continue;
    }
    try {
      auto publication = std::make_shared<Published>();
      publication->generation = generation_;
      publication->key = result->key;
      publication->firstIndex = uint32_t(used_ / sizeof(uint32_t));
      publication->indexCount = uint32_t(data.indices.size());
      publication->nodes = std::move(data.nodes);
      publication->sourceTriangles = std::move(data.sourceTriangles);
      publication->indices = arena_;
      for (auto& node : publication->nodes) node.range[0] += publication->firstIndex;
      pending_.emplace(Pending{std::move(publication), std::move(data.indices), 0});
    } catch (const std::bad_alloc&) { stopped_ = true; }
  }
}
std::shared_ptr<const CoverageGeometryResidency::Published>
CoverageGeometryResidency::find(uint64_t id) const {
  const auto found = entries_.find(id);
  return found == entries_.end() ? nullptr : found->second.published;
}
size_t CoverageGeometryResidency::prepare(unsigned slot) {
  auto& staging = staging_.at(slot);
  if (prepared_) throw std::logic_error("Submit or abort aggregate upload before preparation");
  drain();
  admit();
  if (!pending_) return 0;
  if (!staging.owner) staging = allocate(limits_.uploadBytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true);
  if (!staging.owner) {
    pending_.reset();
    return 0;
  }
  const auto& p = *pending_;
  const size_t bytes = std::min(limits_.uploadBytes,
      p.indices.size() * sizeof(uint32_t) - p.cursor);
  std::memcpy(staging.mapped, reinterpret_cast<const std::byte*>(p.indices.data()) + p.cursor, bytes);
  copy_ = {0, used_ + p.cursor, bytes};
  prepared_ = slot;
  return bytes;
}
void CoverageGeometryResidency::record(VkCommandBuffer cmd, unsigned slot) const {
  const auto& staging = staging_.at(slot);
  if (!prepared_) return;
  if (*prepared_ != slot) throw std::logic_error("Aggregate upload belongs to another slot");
  VkBufferMemoryBarrier b{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER};
  b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
  b.buffer = arena_.buffer.buffer;
  b.offset = copy_.dstOffset;
  b.size = copy_.size;
  b.srcAccessMask = VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT;
  b.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
  vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
                       0, 0, nullptr, 1, &b, 0, nullptr);
  vkCmdCopyBuffer(cmd, staging.buffer.buffer, arena_.buffer.buffer, 1, &copy_);
  b.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
  b.dstAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_INDEX_READ_BIT;
  vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
                       0, 0, nullptr, 1, &b, 0, nullptr);
}
bool CoverageGeometryResidency::submitted(unsigned slot) {
  (void)staging_.at(slot);
  if (!prepared_) return false;
  if (*prepared_ != slot) throw std::logic_error("Aggregate upload belongs to another slot");
  auto& p = *pending_;
  p.cursor += size_t(copy_.size);
  prepared_.reset();
  if (p.cursor != p.indices.size() * sizeof(uint32_t)) return false;
  used_ += p.cursor;
  metadata_ += p.publication->metadataBytes();
  entries_.at(p.publication->key).published = std::move(p.publication);
  pending_.reset(); // Release reordered CPU indices; no allocation on submit.
  ++resident_;
  ++revision_;
  return true;
}
void CoverageGeometryResidency::abort(unsigned slot) {
  (void)staging_.at(slot);
  if (!prepared_) return;
  if (*prepared_ != slot) throw std::logic_error("Aggregate upload belongs to another slot");
  prepared_.reset();
}
bool CoverageGeometryResidency::idle() const {
  return next_ == waiting_.size() && !pending_ && !queue_.status().jobs;
}
} // namespace ovr::detail
