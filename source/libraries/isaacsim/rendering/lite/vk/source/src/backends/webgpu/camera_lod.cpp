// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "camera_lod.h"

#include <ovr/detail/camera_lod.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <thread>

namespace ovr {
namespace {
bool profiled() {
  static const bool enabled = std::getenv("OVR_PROFILE_LOAD") != nullptr;
  return enabled;
}
geometry::LodQueue::Limits queueLimits(bool largeScene) {
  // Vulkan's limits (CameraWork::LodState), with no more workers than the host has spare cores.
  auto limits = largeScene ? geometry::LodQueue::Limits{64, size_t(1) << 30, size_t(128) << 20, 3}
                           : geometry::LodQueue::Limits{};
  const unsigned cores = std::thread::hardware_concurrency();
  limits.workers = std::clamp<size_t>(cores > 2 ? cores - 2 : 1, 1, limits.workers);
  return limits;
}
} // namespace

WebGpuCameraLods::WebGpuCameraLods(bool largeScene)
    : largeScene_(largeScene), pixels_(detail::cameraLodPixels(largeScene)) {}

WebGpuCameraLods::~WebGpuCameraLods() = default;

void WebGpuCameraLods::reset(std::span<const GeometryChunk> chunks, uint32_t indexCapacity) {
  if (queue_) queue_->reset();
  ++revision_;
  entries_.clear();
  waiting_.clear();
  sources_.clear();
  cursor_ = 0;
  prioritiesChanged_ = false;
  uint32_t firstVertex = 0, firstIndex = 0;
  size_t copied = 0;
  // Provider chunks own their immutable geometry, so candidates share it. Borrowed chunks are
  // copied up to a bound, as the Vulkan backend does; ranges of chunks beyond it keep their source
  // geometry.
  constexpr size_t copyLimit = 128u * 1024u * 1024u;
  for (const auto &chunk : chunks) {
    auto owner = chunk.owner;
    if (owner && (chunk.vertices.data() != owner->vertices.data() ||
                  chunk.vertices.size() != owner->vertices.size() ||
                  chunk.indices.data() != owner->indices.data() ||
                  chunk.indices.size() != owner->indices.size()))
      owner.reset();
    const size_t bytes = chunk.vertices.size_bytes() + chunk.indices.size_bytes();
    if (!owner && bytes <= copyLimit - copied) {
      owner = std::make_shared<const GeometryStorage>(
          GeometryStorage{{chunk.vertices.begin(), chunk.vertices.end()},
                          {chunk.indices.begin(), chunk.indices.end()}});
      copied += bytes;
    }
    sources_.push_back({firstVertex, firstIndex, uint32_t(chunk.indices.size()), std::move(owner)});
    firstVertex += uint32_t(chunk.vertices.size());
    firstIndex += uint32_t(chunk.indices.size());
  }
  nextIndex_ = firstIndex;
  capacity_ = std::max(indexCapacity, firstIndex);
}

std::span<const WebGpuCameraLods::Level> WebGpuCameraLods::levels(const Draw &draw) {
  if (draw.indexCount < 384 || draw.firstIndex % 3 || draw.indexCount % 3) return {};
  const uint64_t key = (uint64_t(draw.firstIndex) << 32) | draw.indexCount;
  const uint64_t priority = uint64_t(draw.indexCount) * draw.instanceCount;
  if (auto found = entries_.find(key); found != entries_.end()) {
    if (priority > found->second.priority) {
      found->second.priority = priority;
      prioritiesChanged_ = true;
    }
    return found->second.levels;
  }
  Entry entry;
  entry.priority = priority;
  auto source = std::upper_bound(
      sources_.begin(), sources_.end(), draw.firstIndex,
      [](uint32_t first, const Source &value) { return first < value.firstIndex; });
  // A range outside any retained source is remembered with no levels, so it is not looked up again.
  if (source != sources_.begin()) {
    --source;
    if (source->owner && uint64_t(draw.firstIndex) + draw.indexCount <=
                             uint64_t(source->firstIndex) + source->count) {
      // The generation is the queue's when the request is admitted.
      auto &request = entry.request;
      request.key = key;
      request.source = source->owner;
      request.firstIndex = draw.firstIndex - source->firstIndex;
      request.indexCount = draw.indexCount;
      request.vertexBase = source->firstVertex;
      request.options = detail::cameraLodOptions(largeScene_);
      waiting_.push_back(key);
      prioritiesChanged_ = true;
    }
  }
  return entries_.emplace(key, std::move(entry)).first->second.levels;
}

void WebGpuCameraLods::publish(
    const std::function<void(uint32_t, std::span<const uint32_t>)> &write, size_t byteBudget) {
  if (!queue_ && !unavailable_) {
    try {
      queue_ = std::make_unique<geometry::LodQueue>(queueLimits(largeScene_));
    } catch (const std::exception &error) {
      unavailable_ = true;
      std::fprintf(stderr, "lite.wgpu: rendering without geometry LOD (%s)\n", error.what());
    }
  }
  if (!queue_) return;
  const uint64_t generation = queue_->status().generation;
  size_t written = 0;
  while (written < byteBudget) {
    auto result = queue_->take();
    if (!result) break;
    if (result->generation != generation) continue;
    const auto found = entries_.find(result->key);
    if (found == entries_.end()) continue;
    auto &entry = found->second;
    if (result->error) {
      if (profiled()) {
        try {
          std::rethrow_exception(result->error);
        } catch (const std::exception &e) {
          std::fprintf(stderr, "OVRLOD rejected key=%llu reason=%s\n",
                       (unsigned long long)result->key, e.what());
        } catch (...) {
          std::fprintf(stderr, "OVRLOD rejected key=%llu reason=unknown\n",
                       (unsigned long long)result->key);
        }
      }
      continue;
    }
    // As on Vulkan, a near-identical index list is not worth its residency and selection work. A
    // chain is judged by its finest level; its index list holds every level.
    const auto &lod = result->lod;
    const size_t finest = !lod                     ? 0
                          : lod->levels.size() > 1 ? size_t(lod->levels.front().count)
                                                   : lod->indices.size();
    const char *skip = !lod ? "no-reduction"
                       : uint64_t(finest) * 10 > uint64_t(entry.request.indexCount) * 9
                           ? "small-reduction"
                       : lod->indices.size() > capacity_ - nextIndex_ ? "index-capacity"
                                                                      : nullptr;
    if (skip) {
      if (profiled())
        std::fprintf(stderr, "OVRLOD skipped first=%u original=%u indices=%zu reason=%s\n",
                     uint32_t(result->key >> 32), entry.request.indexCount,
                     lod ? lod->indices.size() : size_t(0), skip);
      continue;
    }
    write(nextIndex_, lod->indices);
    written += lod->indices.size() * sizeof(uint32_t);
    ++revision_;
    if (lod->levels.size() > 1)
      for (const auto &level : lod->levels)
        entry.levels.push_back({nextIndex_ + level.first, level.count, level.error});
    else
      entry.levels.push_back({nextIndex_, uint32_t(lod->indices.size()), lod->error});
    nextIndex_ += uint32_t(lod->indices.size());
    if (profiled())
      std::fprintf(stderr,
                   "OVRLOD published first=%u original=%u indices=%zu levels=%zu error=%g\n",
                   uint32_t(result->key >> 32), entry.request.indexCount, lod->indices.size(),
                   entry.levels.size(), entry.levels.back().error);
  }
  if (prioritiesChanged_) {
    // Prepare repeated, high-triangle ranges before incidental meshes; admitted requests keep their
    // order.
    std::sort(waiting_.begin() + ptrdiff_t(cursor_), waiting_.end(), [&](uint64_t a, uint64_t b) {
      const auto pa = entries_.at(a).priority, pb = entries_.at(b).priority;
      return pa != pb ? pa > pb : a < b;
    });
    prioritiesChanged_ = false;
  }
  while (cursor_ < waiting_.size() && nextIndex_ < capacity_) {
    auto &entry = entries_.at(waiting_[cursor_]);
    entry.request.generation = generation;
    const auto admission = queue_->enqueue(entry.request);
    if (admission == geometry::LodQueue::Admission::Full) break;
    if (admission == geometry::LodQueue::Admission::TooLarge && profiled())
      std::fprintf(stderr, "OVRLOD skipped first=%u original=%u indices=0 reason=queue-capacity\n",
                   uint32_t(entry.request.key >> 32), entry.request.indexCount);
    entry.request.source.reset();
    ++cursor_;
  }
}
} // namespace ovr
