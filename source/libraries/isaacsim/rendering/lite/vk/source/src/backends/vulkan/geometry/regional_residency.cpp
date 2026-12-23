// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "regional_residency.h"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>

namespace ovr::detail {
namespace {
// Experimental (OVR_REGIONAL_LIMIT_SCALE): multiply arena and preparation
// limits so the largest ranges (5-13M indices on DSX) can publish.
RegionalResidency::Limits scaledLimits(RegionalResidency::Limits limits) {
  const char *value = std::getenv("OVR_REGIONAL_LIMIT_SCALE");
  const size_t scale = value ? std::max<size_t>(1, std::strtoul(value, nullptr, 10)) : 1;
  limits.arenaBytes *= scale;
  limits.preparation.inputBytes *= scale;
  limits.preparation.outputBytes *= scale;
  limits.queue.sourceBytes *= scale;
  limits.queue.resultBytes *= scale;
  return limits;
}
} // namespace
RegionalResidency::RegionalResidency(VkPhysicalDevice physical,
                                     Allocate allocate, Limits limits)
    : allocate_(std::move(allocate)), limits_(scaledLimits(limits)), queue_(limits_.queue) {
  const char *profile = std::getenv("OVR_PROFILE_REGIONAL");
  diagnostics_ = std::getenv("OVR_PROFILE_CULL") ||
                 (profile && std::strcmp(profile, "1") == 0);
  VkPhysicalDeviceProperties properties;
  vkGetPhysicalDeviceProperties(physical, &properties);
  limits_.arenaBytes = std::min<size_t>(
      limits_.arenaBytes, properties.limits.maxStorageBufferRange);
  limits_.arenaBytes &= ~size_t(3);
  if (!allocate_ || !limits_.arenaBytes || !limits_.uploadBytes ||
      limits_.uploadBytes % 4 || !limits_.ranges ||
      !limits_.preparation.outputBytes ||
      limits_.preparation.outputBytes > limits_.queue.resultBytes)
    throw std::invalid_argument("Invalid regional residency limits");
  limits_.uploadBytes = std::min(limits_.uploadBytes, limits_.arenaBytes);
  generation_ = queue_.reset();
}
RegionalResidency::~RegionalResidency() = default;
void RegionalResidency::report(uint64_t key, const char *event,
                               const char *outcome, size_t eventBytes) const {
  if (!diagnostics_)
    return;
  std::fprintf(stderr,
      "OVRREGIONALRESIDENCY generation=%llu key=%llu first-index=%u "
      "index-count=%u event=%s outcome=%s event-bytes=%zu used-bytes=%zu "
      "arena-limit=%zu queue-source-limit=%zu queue-result-limit=%zu "
      "input-limit=%zu result-limit=%zu raster-index-limit=%u\n",
      static_cast<unsigned long long>(generation_),
      static_cast<unsigned long long>(key), uint32_t(key >> 32), uint32_t(key),
      event, outcome, eventBytes, publication_.usedBytes(), limits_.arenaBytes,
      limits_.queue.sourceBytes, limits_.queue.resultBytes,
      limits_.preparation.inputBytes, limits_.preparation.outputBytes,
      limits_.maxRasterIndex);
}
RegionalResidency::Allocation
RegionalResidency::allocate(size_t bytes, VkBufferUsageFlags usage,
                            bool mapped) {
  Allocation allocation;
  try {
    allocation = allocate_(bytes, usage, mapped);
  } catch (const std::bad_alloc &) {
    // Optional optimization must not make source geometry unavailable.
  }
  if (!allocation.owner) {
    admissionStopped_ = true;
    return {};
  }
  if (!allocation.buffer.buffer || allocation.buffer.offset != 0 ||
      allocation.buffer.range != bytes || (mapped && !allocation.mapped))
    throw std::invalid_argument("Invalid regional residency allocation");
  return allocation;
}
void RegionalResidency::reset(std::span<const GeometryChunk> chunks) {
  resetSources(std::make_shared<const GeometrySources>(chunks, limits_.borrowedBytes));
}
void RegionalResidency::resetSources(std::shared_ptr<const GeometrySources> sources) {
  generation_ = queue_.reset();
  sources_ = std::move(sources);
  entries_.clear();
  waiting_.clear();
  cursor_ = resident_ = 0;
  prioritiesChanged_ = admissionStopped_ = false;
  preparedSlot_.reset();
  pendingKey_.reset();
  // Retired arena/staging allocations can be reused across scene replacement.
  if (arena_.owner)
    publication_.reset(generation_, arena_.buffer);
  ++revision_;
}
RegionalResidency::Admission RegionalResidency::request(const Draw &draw) {
  const auto id = key(draw);
  // Experimental (OVR_REGIONAL_MIN_INDICES): restrict clusters to large
  // ranges; smaller ranges keep camera work and its whole-range LOD.
  static const uint32_t minimumIndices = [] {
    const char *value = std::getenv("OVR_REGIONAL_MIN_INDICES");
    return std::max<uint32_t>(384, value ? uint32_t(std::strtoul(value, nullptr, 10)) : 0u);
  }();
  if (draw.indexCount < minimumIndices || draw.firstIndex % 3 || draw.indexCount % 3 ||
      !draw.instanceCount) {
    report(id, "request", !draw.instanceCount ? "empty" :
        draw.indexCount < minimumIndices ? "small-range" : "unaligned-range");
    return Admission::Unsupported;
  }
  const uint64_t priority = uint64_t(draw.indexCount) * draw.instanceCount;
  if (auto found = entries_.find(id); found != entries_.end()) {
    if (priority > found->second.priority) {
      found->second.priority = priority;
      prioritiesChanged_ = true;
    }
    return Admission::Existing;
  }
  if (admissionStopped_ || entries_.size() == limits_.ranges) {
    report(id, "request", admissionStopped_ ? "admission-stopped" : "range-limit");
    return Admission::Full;
  }
  const auto* source = sources_ ? sources_->find(draw.firstIndex, draw.indexCount) : nullptr;
  if (!source) {
    report(id, "request", "unsupported-source-range");
    return Admission::Unsupported;
  }
  Entry entry;
  entry.vertex = source->vertex;
  entry.vertices = uint32_t(source->owner->vertices.size());
  entry.priority = priority;
  entry.request = {generation_,
                   id,
                   source->owner,
                   draw.firstIndex - source->index,
                   draw.indexCount,
                   source->vertex,
                   {},
                   limits_.preparation};
  entries_.emplace(id, std::move(entry));
  waiting_.push_back(id);
  prioritiesChanged_ = true;
  report(id, "request", "accepted");
  return Admission::Accepted;
}
void RegionalResidency::admit() {
  if (prioritiesChanged_) {
    std::sort(waiting_.begin() + cursor_, waiting_.end(), [&](auto a, auto b) {
      const auto pa = entries_.at(a).priority, pb = entries_.at(b).priority;
      return pa != pb ? pa > pb : a < b;
    });
    prioritiesChanged_ = false;
  }
  while (cursor_ < waiting_.size()) {
    auto &entry = entries_.at(waiting_[cursor_]);
    if (admissionStopped_) {
      report(entry.request.key, "queue", "admission-stopped");
      entry.request.source.reset();
      ++cursor_;
      continue;
    }
    const auto admission = queue_.enqueue(entry.request);
    if (admission == geometry::LodQueue::Admission::Full) {
      if (!entry.queueBlocked)
        report(entry.request.key, "queue", "full");
      entry.queueBlocked = true;
      break;
    }
    if (diagnostics_) {
      const auto &source = *entry.request.source;
      const size_t bytes = source.vertices.capacity() * sizeof(Vertex) +
                           source.indices.capacity() * sizeof(uint32_t);
      using Admission = geometry::LodQueue::Admission;
      report(entry.request.key, "queue",
             admission == Admission::Queued ? "queued" :
             admission == Admission::TooLarge ? "too-large" :
             admission == Admission::Stale ? "stale" : "duplicate", bytes);
    }
    entry.request.source.reset();
    ++cursor_;
  }
}
void RegionalResidency::drain() {
  // At most one result leaves the queue's accounting while being uploaded.
  for (size_t n = 0; !publication_.pending() && n < limits_.queue.jobs; ++n) {
    auto result = queue_.take();
    if (!result)
      break;
    if (result->generation != generation_)
      continue;
    auto &entry = entries_.at(result->key);
    if (admissionStopped_ || result->error || !result->regional) {
      const char *outcome = admissionStopped_ ? "admission-stopped" : "no-result";
      if (diagnostics_ && result->error) {
        try {
          std::rethrow_exception(result->error);
        } catch (const std::bad_alloc &) { outcome = "allocation-failed"; }
        catch (const std::length_error &) { outcome = "preparation-limit"; }
        catch (const std::invalid_argument &) { outcome = "invalid-input"; }
        catch (...) { outcome = "preparation-failed"; }
      }
      report(result->key, "prepare", outcome);
      continue;
    }
    // Test capacity before allocating an arena. Optional preparation failure
    // retains the original draw and never partially publishes a candidate.
    bool rasterIndexLimit = false;
    size_t uploadBytes = 0;
    try {
      const auto layout = geometry::planRegionalUpload(
          *result->regional, publication_.usedBytes(), limits_.arenaBytes,
          entry.vertex, entry.vertices, limits_.sourceIndices, limits_.packedIndices,
          limits_.provokingIndices);
      uploadBytes = layout.end - layout.begin;
      if (limits_.packedIndices) {
        const auto clusters = layout.sections[geometry::RegionalUploadLayout::Clusters];
        const uint64_t lastCluster = (clusters.offset + clusters.bytes) /
                                        sizeof(geometry::LodRegionCluster) - 1;
        const uint64_t largest = limits_.provokingIndices
            ? (lastCluster << 8) | 255u : (lastCluster << 7) | 127u;
        if (largest > limits_.maxRasterIndex) {
          rasterIndexLimit = true;
          throw std::length_error("Packed regional index exceeds device limit");
        }
      }
    } catch (const std::length_error &error) {
      report(result->key, "publication",
          rasterIndexLimit ? "raster-index-limit" :
          std::strcmp(error.what(), "Regional publication exceeds arena capacity") == 0
              ? "arena-capacity" : "layout-addressing-limit", uploadBytes);
      // The append-only arena cannot admit the next priority result. Stop
      // new preparation until reset instead of burning a worker on the rest
      // of the scene without space to publish it. Already queued work drains
      // within the existing bound; resident geometry and originals stay valid.
      admissionStopped_ = true;
      continue;
    }
    if (!arena_.owner) {
      arena_ = allocate(
          limits_.arenaBytes,
          VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
              VK_BUFFER_USAGE_TRANSFER_DST_BIT |
              (limits_.sourceIndices ? VK_BUFFER_USAGE_INDEX_BUFFER_BIT : 0),
          false);
      if (!arena_.owner) {
        report(result->key, "publication", "arena-allocation-failed", limits_.arenaBytes);
        continue;
      }
      publication_.reset(generation_, arena_.buffer);
    }
    if (publication_.enqueue(generation_, result->key,
                             std::move(*result->regional), entry.vertex,
                             entry.vertices, limits_.sourceIndices,
                             limits_.packedIndices, limits_.provokingIndices) !=
        RegionalPublication::Admission::Accepted)
      throw std::logic_error(
          "Regional residency publication admission changed");
    pendingKey_ = result->key;
    report(result->key, "publication", "upload-pending", uploadBytes);
  }
}
const RegionalPublication::Published *
RegionalResidency::find(uint64_t key) const {
  const auto entry = entries_.find(key);
  return entry != entries_.end() && entry->second.published
             ? &*entry->second.published
             : nullptr;
}
size_t RegionalResidency::prepare(unsigned slot) {
  auto &staging = staging_.at(slot);
  if (preparedSlot_)
    throw std::logic_error(
        "Regional frame must submit or abort before preparation");
  drain();
  admit();
  if (!publication_.pending())
    return 0;
  if (!staging.owner)
    staging =
        allocate(limits_.uploadBytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true);
  if (!staging.owner) {
    if (pendingKey_)
      report(*pendingKey_, "publication", "staging-allocation-failed", limits_.uploadBytes);
    publication_.discard();
    pendingKey_.reset();
    return 0;
  }
  const size_t bytes = publication_.prepare(
      slot, staging.buffer, staging.mapped, limits_.uploadBytes);
  preparedSlot_ = slot;
  return bytes;
}
void RegionalResidency::record(VkCommandBuffer cmd, unsigned slot) const {
  (void)staging_.at(slot);
  if (preparedSlot_) {
    if (*preparedSlot_ != slot)
      throw std::logic_error("Regional upload belongs to another frame slot");
    publication_.record(cmd, slot);
  }
}
bool RegionalResidency::submitted(unsigned slot) {
  (void)staging_.at(slot);
  if (!preparedSlot_)
    return false;
  if (*preparedSlot_ != slot)
    throw std::logic_error("Regional upload belongs to another frame slot");
  auto published = publication_.submitted(slot);
  preparedSlot_.reset();
  if (!published)
    return false;
  auto &entry = entries_.at(published->key);
  entry.published = *published;
  pendingKey_.reset();
  ++revision_;
  ++resident_;
  report(published->key, "publication", "published",
         published->layout.end - published->layout.begin);
  return true;
}
void RegionalResidency::abort(unsigned slot) {
  (void)staging_.at(slot);
  if (!preparedSlot_)
    return;
  publication_.abort(slot);
  preparedSlot_.reset();
}
bool RegionalResidency::idle() const {
  const auto status = queue_.status();
  return cursor_ == waiting_.size() && !publication_.pending() && !status.jobs;
}
} // namespace ovr::detail
