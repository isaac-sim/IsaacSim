// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "camera_lod.h"

#include <ovr/detail/camera_lod.h>
#include <algorithm>
#include <bit>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <type_traits>

namespace ovr::detail {
uint32_t CameraWork::indexCapacity(uint32_t original) const {
  if (!lodMode_ || uint64_t(original) * 4 >= maxRange_)
    return original;
  // Large scenes keep a level chain per candidate (5.25% of its source by
  // default); the extra allowance also covers longer chains.
  const uint64_t extra = std::min(
      {uint64_t(original), largeScene_ ? uint64_t(original) : uint64_t(16u * 1024u * 1024u),
       uint64_t(UINT32_MAX - original), uint64_t(maxRange_ / 4 - original)});
  return original + uint32_t(extra);
}
void CameraWork::resetLods(std::span<const GeometryChunk> chunks,
                           uint32_t capacity) {
  if (!lodMode_)
    return;
  auto &state = *lod_;
  state.generation = state.queue.reset();
  state.entries.clear();
  state.waiting.clear();
  state.published.clear();
  state.sources.clear();
  state.uploads.clear();
  state.cursor = 0;
  state.nextTable = state.tableCapacity = 0;
  state.nextNode = state.nodeCapacity = 0;
  state.prioritiesChanged = state.idleReported = false;
  state.revision = 1;
  state.capacity = capacity;
  uint32_t firstVertex = 0, firstIndex = 0;
  size_t copied = 0;
  // Native callers can still borrow geometry. Bound the optional retained copy;
  // provider chunks already own their immutable data, so they need no copy.
  constexpr size_t copyLimit = 128u * 1024u * 1024u;
  for (const auto &chunk : chunks) {
    auto owner = chunk.owner;
    if (owner && (chunk.vertices.data() != owner->vertices.data() ||
                  chunk.vertices.size() != owner->vertices.size() ||
                  chunk.indices.data() != owner->indices.data() ||
                  chunk.indices.size() != owner->indices.size()))
      owner.reset();
    const size_t bytes =
        chunk.vertices.size_bytes() + chunk.indices.size_bytes();
    if (!owner && bytes <= copyLimit - copied) {
      owner = std::make_shared<const GeometryStorage>(
          GeometryStorage{{chunk.vertices.begin(), chunk.vertices.end()},
                          {chunk.indices.begin(), chunk.indices.end()}});
      copied += bytes;
    }
    state.sources.push_back({firstVertex, firstIndex,
                             uint32_t(chunk.indices.size()), std::move(owner)});
    firstVertex += uint32_t(chunk.vertices.size());
    firstIndex += uint32_t(chunk.indices.size());
  }
  state.nextIndex = firstIndex;
  state.capacity = std::max(state.capacity, firstIndex);
  for (auto &slot : slots_) {
    slot.lodRevision = 0;
    slot.lodCopies.clear();
    slot.lodProgress.clear();
  }
}
void CameraWork::registerLod(const Draw &draw) {
  if (!lod_ || draw.indexCount < 384 || draw.firstIndex % 3 ||
      draw.indexCount % 3)
    return;
  auto &s = *lod_;
  const uint64_t key = (uint64_t(draw.firstIndex) << 32) | draw.indexCount;
  const uint64_t priority = uint64_t(draw.indexCount) * draw.instanceCount;
  if (auto found = s.entries.find(key); found != s.entries.end()) {
    if (priority > found->second.priority) {
      found->second.priority = priority;
      s.prioritiesChanged = true;
    }
    return;
  }
  auto source =
      std::upper_bound(s.sources.begin(), s.sources.end(), draw.firstIndex,
                       [](uint32_t first, const LodState::Source &value) {
                         return first < value.firstIndex;
                       });
  if (source == s.sources.begin())
    return;
  --source;
  if (!source->owner || uint64_t(draw.firstIndex) + draw.indexCount >
                            uint64_t(source->firstIndex) + source->count)
    return;
  LodState::Entry entry;
  entry.priority = priority;
  entry.request = {s.generation,
                   key,
                   source->owner,
                   draw.firstIndex - source->firstIndex,
                   draw.indexCount,
                   source->firstVertex,
                   cameraLodOptions(largeScene_)};
  // Reserve level table space for the key's possible chain.
  if (entry.request.options.levels > 1)
    s.tableCapacity += entry.request.options.levels;
  s.entries.emplace(key, std::move(entry));
  s.waiting.push_back(key);
  s.prioritiesChanged = true;
  s.idleReported = false;
}
void CameraWork::prepareLodUpload(unsigned index) {
  if (!lod_)
    return;
  auto &s = *lod_;
  auto &slot = slots_.at(index);
  slot.lodCopies.clear();
  slot.lodProgress.clear();
  if (!slot.lodAllowed)
    return;
  // Admit completions while the staged backlog is below two frames of budget.
  // Admission reserves index and node ranges; records are published only when
  // a candidate's upload has been submitted.
  const auto backlog = [&] {
    size_t bytes = 0;
    for (const auto &upload : s.uploads)
      bytes += (upload.completion.lod->indices.size() - upload.offset) * 4 +
               (upload.completion.hierarchy.size() - upload.nodeOffset) *
                   sizeof(geometry::HierarchyNode);
    return bytes;
  };
  size_t pending = backlog();
  for (unsigned i = 0; pending < 2 * LodState::uploadBytes && i < LodState::maximumTakes; ++i) {
    auto result = s.queue.take();
    if (!result)
      break;
    if (result->generation != s.generation)
      continue;
    auto &entry = s.entries.at(result->key);
    if (result->error) {
      if (std::getenv("OVR_PROFILE_LOAD")) {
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
    // A near-identical index list consumes residency and per-frame selection
    // work without meaningful geometry savings. Retain the original instead.
    // A chain is judged by its finest level; its index list holds every level.
    const auto finest = !result->lod ? size_t(0) : result->lod->levels.size() > 1
        ? size_t(result->lod->levels.front().count) : result->lod->indices.size();
    const char* skip = !result->lod ? "no-reduction" :
        uint64_t(finest) * 10 > uint64_t(entry.request.indexCount) * 9 ? "small-reduction" :
        result->lod->indices.size() > s.capacity - s.nextIndex ? "index-capacity" :
        result->hierarchy.empty() ? "no-hierarchy" :
        result->hierarchy.size() > s.nodeCapacity - s.nextNode ? "node-capacity" : nullptr;
    if (skip) {
      if (std::getenv("OVR_PROFILE_LOAD"))
        std::fprintf(stderr,"OVRLOD skipped first=%u original=%u indices=%zu reason=%s\n",
            uint32_t(result->key>>32),entry.request.indexCount,
            result->lod?result->lod->indices.size():size_t(0),skip);
      continue;
    }
    const auto indexCount = uint32_t(result->lod->indices.size());
    const auto nodeCount = uint32_t(result->hierarchy.size());
    const auto &levels = result->lod->levels;
    if (levels.size() > 1) {
      if (levels.size() > s.tableCapacity - std::min(s.nextTable, s.tableCapacity)) {
        if (std::getenv("OVR_PROFILE_LOAD"))
          std::fprintf(stderr,"OVRLOD skipped first=%u original=%u indices=%u reason=table-capacity\n",
              uint32_t(result->key>>32),entry.request.indexCount,indexCount);
        continue;
      }
      entry.levels = levels;
      for (auto &level : entry.levels) level.first += s.nextIndex;
      entry.table = s.nextTable;
      s.nextTable += uint32_t(levels.size());
      // first is resolved per slot: the table follows that plan's records.
      entry.record = {0, uint32_t(levels.size()) | lodChainBit,
                      std::bit_cast<uint32_t>(result->lod->error), 0};
    } else {
      entry.levels.clear();
      entry.record = {s.nextIndex, indexCount,
                      std::bit_cast<uint32_t>(result->lod->error), s.nextNode << 1};
    }
    pending += size_t(indexCount) * 4 + size_t(nodeCount) * sizeof(geometry::HierarchyNode);
    s.uploads.push_back({std::move(*result), s.nextIndex, s.nextNode});
    s.nextIndex += indexCount;
    s.nextNode += nodeCount;
  }
  if (s.uploads.empty())
    return;
  if (!slot.lodStaging.handle)
    slot.lodStaging =
        allocate(LodState::uploadBytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true, true);
  // Only append into unreferenced coherent memory. No submitted slot can
  // address a candidate's range until all of it is ready. Host writes become
  // visible through the following queue submission; original nodes never move.
  auto *staging = static_cast<uint32_t *>(slot.lodStaging.mapped);
  auto *nodesOut = static_cast<geometry::HierarchyNode *>(geometryBuffer_.mapped);
  size_t budget = LodState::uploadBytes, staged = 0;
  for (size_t u = 0; u < s.uploads.size() && budget; ++u) {
    const auto &upload = s.uploads[u];
    const auto &data = upload.completion.lod->indices;
    const auto &nodes = upload.completion.hierarchy;
    const size_t count = std::min(data.size() - upload.offset, budget / 4);
    if (count) {
      std::memcpy(staging + staged, data.data() + upload.offset, count * 4);
      slot.lodCopies.push_back({VkDeviceSize(staged) * 4,
                                VkDeviceSize(upload.indexBase + upload.offset) * 4,
                                VkDeviceSize(count) * 4});
      staged += count;
      budget -= count * 4;
    }
    const size_t nodeCount = std::min(nodes.size() - upload.nodeOffset,
                                      budget / sizeof(geometry::HierarchyNode));
    // A chain's hierarchy addresses its coarsest level.
    const auto &chain = upload.completion.lod->levels;
    const uint32_t hierarchyBase = upload.indexBase + (chain.size() > 1 ? chain.back().first : 0u);
    for (size_t i = 0; i < nodeCount; ++i) {
      auto node = nodes[upload.nodeOffset + i];
      node.range[0] += hierarchyBase;
      node.range[2] += upload.nodeBase;
      nodesOut[upload.nodeBase + upload.nodeOffset + i] = node;
    }
    budget -= nodeCount * sizeof(geometry::HierarchyNode);
    const bool final = upload.offset + count == data.size() &&
                       upload.nodeOffset + nodeCount == nodes.size();
    slot.lodProgress.push_back({u, upload.offset + count, upload.nodeOffset + nodeCount, final});
    if (!final)
      break;
  }
}
uint32_t CameraWork::lodTableCapacity() const {
  return lod_ ? lod_->tableCapacity : 0;
}
void CameraWork::prepareLodRecords(unsigned index, bool rebuilt, const Plan& plan) {
  if (!lod_)
    return;
  auto &s = *lod_;
  auto &slot = slots_.at(index);
  if (s.prioritiesChanged) {
    // Prioritize repeated/high-triangle prototypes before incidental meshes.
    // This uses the retained draw plan, never GPU visibility readback or an
    // asset-specific list. Already admitted requests keep their queue order.
    std::sort(s.waiting.begin() + s.cursor, s.waiting.end(),
              [&](uint64_t a, uint64_t b) {
                const auto pa = s.entries.at(a).priority,
                           pb = s.entries.at(b).priority;
                return pa != pb ? pa > pb : a < b;
              });
    s.prioritiesChanged = false;
  }
  if (slot.lodAllowed)
    while (s.cursor < s.waiting.size() && s.nextIndex < s.capacity) {
      auto &entry = s.entries.at(s.waiting[s.cursor]);
      const auto admission = s.queue.enqueue(entry.request);
      if (admission == geometry::LodQueue::Admission::Full)
        break;
      if(admission==geometry::LodQueue::Admission::TooLarge && std::getenv("OVR_PROFILE_LOAD"))
        std::fprintf(stderr,"OVRLOD skipped first=%u original=%u indices=0 reason=queue-capacity\n",
            uint32_t(entry.request.key>>32),entry.request.indexCount);
      entry.request.source.reset();
      ++s.cursor;
    }
  if (!s.idleReported && s.cursor == s.waiting.size() && s.uploads.empty() &&
      !s.queue.status().jobs) {
    s.idleReported = true;
    if (std::getenv("OVR_PROFILE_LOAD"))
      std::fprintf(stderr, "OVRLOD idle candidates=%zu publications=%llu\n",
                   s.entries.size(), (unsigned long long)(s.revision - 1));
  }
  auto *records = static_cast<LodRecord *>(
      deviceInputs_ ? slot.lodRecordStaging.mapped : slot.lodRecords.mapped);
  if (!records)
    return;
  const auto written = [&](size_t first, size_t count) {
    if (deviceInputs_ && count)
      slot.lodDirty.push_back({uint32_t(first), uint32_t(count)});
  };
  if (rebuilt) {
    std::fill_n(records, plan.inputs->scratch.size(), LodRecord{});
    written(0, plan.inputs->scratch.size());
    slot.lodRevision = 0;
  }
  if (slot.lodRevision == s.revision && !slot.lodFinishing())
    return;
  // Targets are sorted by key when the plan inputs are built. Visit only keys
  // published after this slot's revision, plus the entry staged for upload.
  const auto &targets = plan.inputs->lodTargets;
  const auto write = [&](uint64_t key) {
    const auto found = s.entries.find(key);
    if (found == s.entries.end())
      return;
    const auto range = std::equal_range(
        targets.begin(), targets.end(), key, [](const auto &a, const auto &b) {
          if constexpr (std::is_same_v<std::decay_t<decltype(a)>, uint64_t>) return a < b.key;
          else return a.key < b;
        });
    if (range.first == range.second)
      return;
    auto record = found->second.record;
    if (record.count & lodChainBit) {
      // Level table entries share the record layout, after this plan's records.
      const size_t table = plan.inputs->scratch.size() + found->second.table;
      const auto &levels = found->second.levels;
      for (size_t i = 0; i < levels.size(); ++i)
        records[table + i] = {levels[i].first, levels[i].count,
                              std::bit_cast<uint32_t>(levels[i].error), 0};
      written(table, levels.size());
      record.first = uint32_t(table);
    }
    for (auto at = range.first; at != range.second; ++at) {
      std::fill_n(records + at->first, at->count, record);
      written(at->first, at->count);
    }
  };
  const auto since = std::upper_bound(
      s.published.begin(), s.published.end(), slot.lodRevision,
      [](uint64_t revision, const auto &entry) { return revision < entry.first; });
  for (auto at = since; at != s.published.end(); ++at)
    write(at->second);
  for (const auto &progress : slot.lodProgress)
    if (progress.final)
      write(s.uploads[progress.upload].completion.key);
  slot.lodRevision = s.revision;
}
void CameraWork::recordUploads(VkCommandBuffer command, unsigned index,
                               VkBuffer destination) {
  auto &slot = slots_.at(index);
  recordInputUploads(command, slot);
  if (!lod_ || slot.lodCopies.empty())
    return;
  vkCmdCopyBuffer(command, slot.lodStaging.handle, destination,
                  uint32_t(slot.lodCopies.size()), slot.lodCopies.data());
  VkMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  barrier.srcStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
  barrier.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
  barrier.dstStageMask = VK_PIPELINE_STAGE_2_ALL_GRAPHICS_BIT |
                         VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  barrier.dstAccessMask =
      VK_ACCESS_2_INDEX_READ_BIT | VK_ACCESS_2_SHADER_READ_BIT;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.memoryBarrierCount = 1;
  dependency.pMemoryBarriers = &barrier;
  vkCmdPipelineBarrier2(command, &dependency);
}
void CameraWork::submitLodUpload(unsigned index) {
  auto &slot = slots_.at(index);
  if (!lod_ || slot.lodProgress.empty())
    return;
  auto &s = *lod_;
  size_t finished = 0;
  for (const auto &progress : slot.lodProgress) {
    auto &upload = s.uploads[progress.upload];
    upload.offset = progress.offset;
    upload.nodeOffset = progress.nodeOffset;
    if (!progress.final)
      continue;
    ++finished;
    const auto key = upload.completion.key;
    auto &entry = s.entries.at(key);
    entry.revision = ++s.revision;
    s.published.emplace_back(entry.revision, key);
    if (std::getenv("OVR_PROFILE_LOAD"))
      std::fprintf(
          stderr, "OVRLOD published first=%u original=%u indices=%u error=%g nodes=%zu\n",
          uint32_t(key >> 32), uint32_t(key), entry.record.count,
          std::bit_cast<float>(entry.record.error), upload.completion.hierarchy.size());
  }
  // Finished uploads form a prefix of the FIFO.
  s.uploads.erase(s.uploads.begin(), s.uploads.begin() + ptrdiff_t(finished));
  slot.lodCopies.clear();
  slot.lodProgress.clear();
}
} // namespace ovr::detail
