// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "software_scene_records.h"

#include <ovr/detail/draw_order.h>

#include <algorithm>
#include <bit>
#include <cstring>
#include <numeric>
#include <stdexcept>

namespace ovr::detail {
namespace {
uint32_t word(uint64_t value) {
  if (value > UINT32_MAX) throw std::runtime_error("Software scene exceeds 32-bit addressing");
  return uint32_t(value);
}
std::shared_ptr<const SoftwareGeometry> layoutGeometry(const SoftwareGeometryKey &key,
                                                       std::vector<SoftwareRange> ranges) {
  auto next = std::make_shared<SoftwareGeometry>();
  next->key = key;
  next->ranges = std::move(ranges);
  std::vector<uint32_t> order(next->ranges.size());
  std::iota(order.begin(), order.end(), 0u);
  // Descending powers of two make every task prefix aligned to its mesh's
  // leaf count. Global reduction dispatches can therefore share one schedule.
  std::stable_sort(order.begin(), order.end(), [&](uint32_t a, uint32_t b) {
    return softwareLeaves(next->ranges[a].count / 3) > softwareLeaves(next->ranges[b].count / 3);
  });
  next->ids.resize(order.size());
  auto &metadata = next->metadata;
  metadata.assign(16 + order.size() * 8, 0);
  uint64_t nodeCount = 0, taskCount = 0;
  for (uint32_t id = 0; id < order.size(); ++id) {
    const auto range = next->ranges[order[id]];
    const uint32_t count = softwareLeaves(range.count / 3);
    next->ids[order[id]] = id;
    const uint32_t p = 16 + id * 8;
    metadata[p] = range.first;
    metadata[p + 1] = range.count;
    metadata[p + 2] = word(nodeCount);
    metadata[p + 3] = count - 1;
    metadata[p + 4] = word(taskCount);
    metadata[p + 5] = count;
    nodeCount += uint64_t(count) * 2 - 1;
    taskCount += count;
    next->maximum = std::max(next->maximum, count);
  }
  next->count = word(taskCount);
  metadata[0] = word(order.size());
  metadata[1] = next->count;
  metadata[2] = next->maximum;
  metadata[3] = 16;
  metadata[4] = word(metadata.size());
  metadata[5] = word(metadata.size() + nodeCount * 8);
  metadata[6] = word(nodeCount);
  metadata[7] = key.split ? 3 : 11;
  metadata[8] = key.split ? word(uint64_t(key.vertexCount) * 6 + 3) : 9;
  metadata[9] = key.split ? 5 : 11;
  metadata[10] = key.vertexCount;
  metadata[11] = key.indexCount;
  next->arenaBytes = (uint64_t(metadata[5]) + taskCount * 2) * 4;
  return next;
}
} // namespace

uint32_t softwareLeaves(uint32_t count) {
  if (count > (1u << 30)) throw std::runtime_error("Software scene hierarchy is too large");
  return std::bit_ceil(std::max(1u, count));
}
SoftwareSceneLayout softwareSceneLayout(uint32_t objects, uint32_t instanceCount,
                                        const std::array<float, 4> &origin) {
  SoftwareSceneLayout result;
  result.leaves = softwareLeaves(objects);
  auto &header = result.header;
  header[0] = objects;
  header[1] = result.leaves - 1;
  header[2] = 16;
  header[3] = word(16ull + (uint64_t(result.leaves) * 2 - 1) * 8);
  header[4] = word(uint64_t(header[3]) + uint64_t(objects) * 16);
  header[5] = word(uint64_t(header[4]) + uint64_t(objects) * 4);
  header[6] = sizeof(Instance) / 4;
  header[7] = instanceCount;
  std::memcpy(header.data() + 8, origin.data(), sizeof(origin));
  // Scene sort keys are three words: 63-bit Morton code and object (H46).
  result.arenaBytes = (uint64_t(header[5]) + uint64_t(result.leaves) * 3) * 4;
  result.objectOffset =
      (16ull + (uint64_t(result.leaves) * 2 - 1) * 8 + uint64_t(objects) * 16) * 4;
  result.uploadBytes = 64ull + uint64_t(objects) * sizeof(SoftwareObject);
  return result;
}
namespace {
void reduce(std::vector<SoftwareBuild> &jobs, uint32_t kind, uint32_t count, uint32_t maximum) {
  for (uint32_t level = 1; (maximum >> level) != 0; ++level)
    jobs.push_back({1, kind, level, count >> level, 0, 0});
}
} // namespace
void softwareConstruct(std::vector<SoftwareBuild> &jobs, uint32_t kind, uint32_t count,
                       uint32_t maximum) {
  jobs.push_back({0, kind, 0, count, 0, 0});
  reduce(jobs, kind, count, maximum);
  jobs.push_back({2, kind, 0, count, 0, 0});
  for (uint32_t k = 2; k <= maximum; k *= 2)
    for (uint32_t j = k / 2; j; j /= 2) jobs.push_back({3, kind, 0, count, k, j});
  jobs.push_back({0, kind, 0, count, 0, 1});
  reduce(jobs, kind, count, maximum);
}
void softwareRefitGeometry(std::vector<SoftwareBuild> &jobs, uint32_t count, uint32_t maximum) {
  jobs.push_back({0, 0, 0, count, 0, 2});
  reduce(jobs, 0, count, maximum);
}
void softwareRefit(std::vector<SoftwareBuild> &jobs, uint32_t leaves) {
  jobs.push_back({0, 1, 0, leaves, 0, 2});
  reduce(jobs, 1, leaves, leaves);
}

std::shared_ptr<const SoftwareGeometry>
SoftwareSceneRecords::prepare(const SoftwareGeometryKey &key, std::span<const Draw> draws,
                              uint32_t instanceCount, std::span<const uint32_t> commonKinds,
                              std::span<const uint8_t> materialBlending) {
  if ((!commonKinds.empty() && commonKinds.size() != instanceCount) ||
      materialBlending.size() != commonKinds.size())
    throw std::invalid_argument("Software material mapping differs from instances");
  const uint32_t indexCount = key.indexCount;
  const bool sameDraws =
      memoValid_ && instanceCount == memoInstanceCount_ && indexCount == memoIndexCount_ &&
      detail::sameDraws(draws, memoDraws_) &&
      std::equal(commonKinds.begin(), commonKinds.end(), memoKinds_.begin(), memoKinds_.end()) &&
      std::equal(materialBlending.begin(), materialBlending.end(), memoBlending_.begin(),
                 memoBlending_.end());
  if (!sameDraws) {
    memoValid_ = false;
    ranges_.clear();
    ranges_.reserve(draws.size());
    for (const auto &draw : draws) {
      if (draw.indexCount % 3 || uint64_t(draw.firstIndex) + draw.indexCount > indexCount ||
          uint64_t(draw.firstInstance) + draw.instanceCount > instanceCount)
        throw std::runtime_error("Invalid software scene draw range");
      if (draw.indexCount) ranges_.push_back({draw.firstIndex, draw.indexCount});
    }
    std::sort(ranges_.begin(), ranges_.end());
    ranges_.erase(std::unique(ranges_.begin(), ranges_.end()), ranges_.end());
  }
  if (!geometry_ || geometry_->ranges != ranges_ || geometry_->key != key)
    geometry_ = layoutGeometry(key, ranges_);
  if (!sameDraws || geometry_ != memoGeometry_) {
    objects_.clear();
    for (const auto &draw : draws)
      if (draw.indexCount) {
        const auto at = std::lower_bound(geometry_->ranges.begin(), geometry_->ranges.end(),
                                         SoftwareRange{draw.firstIndex, draw.indexCount}) -
                        geometry_->ranges.begin();
        for (uint32_t i = 0; i < draw.instanceCount; ++i)
          objects_.push_back(
              {geometry_->ids[at], draw.firstInstance + i,
               uint32_t(draw.cullBackFaces) | (uint32_t(draw.frontFaceClockwise) << 1) |
                   ((!commonKinds.empty() && commonKinds[draw.firstInstance + i]) ? 4u : 0u) |
                   ((!materialBlending.empty() && materialBlending[draw.firstInstance + i]) ? 8u
                                                                                            : 0u),
               0});
      }
    memoGeometry_ = geometry_;
    if (!sameDraws) {
      memoDraws_.assign(draws.begin(), draws.end());
      memoKinds_.assign(commonKinds.begin(), commonKinds.end());
      memoBlending_.assign(materialBlending.begin(), materialBlending.end());
      memoInstanceCount_ = instanceCount;
      memoIndexCount_ = indexCount;
      memoValid_ = true;
    }
  }
  // Only retained consumers need cross-slot membership publication. Ordinary
  // finite-connection modes retain their previous CPU work and allocations.
  if (trackMembership_ && (previousGeometry_ != geometry_ || previousObjects_ != objects_)) {
    previousGeometry_ = geometry_;
    previousObjects_ = objects_;
    ++membershipGeneration_;
  }
  if (objects_.size() > UINT32_MAX)
    throw std::runtime_error("Software scene exceeds 32-bit addressing");
  return geometry_;
}
void SoftwareSceneRecords::reset() {
  geometry_.reset();
  previousGeometry_.reset();
  previousObjects_.clear();
  if (trackMembership_) ++membershipGeneration_;
}
} // namespace ovr::detail
