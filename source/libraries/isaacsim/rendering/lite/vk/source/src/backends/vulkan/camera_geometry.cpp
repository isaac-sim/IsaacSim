// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "camera_work.h"
#include "camera_lod.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <ovr/geometry.h>
#include <stdexcept>

namespace ovr::detail {
void CameraWork::upload(std::span<const GeometryChunk> chunks, uint32_t capacity,
                       std::shared_ptr<const RasterIndexTable> rasterIndices) {
  rasterIndices_ = std::move(rasterIndices);
  latestPlan_.reset();
  latestObservation_={};
  for(auto& slot:slots_) {
    // Geometry replacement requires retirement, but keep record ownership
    // with each slot until its next prepare also replaces its descriptors.
    slot.planValid=false;slot.seedHistoryReady=false;
  }
  resetLods(chunks, capacity);
  if (!meshletMode_)
    return;
  std::vector<Vertex> vertices;
  std::vector<uint32_t> indices;
  std::span<const Vertex> vertexSpan;
  std::span<const uint32_t> indexSpan;
  if (chunks.size() == 1) {
    vertexSpan = chunks[0].vertices;
    indexSpan = chunks[0].indices;
  } else {
    size_t nv = 0, ni = 0;
    for (const auto &chunk : chunks) {
      nv += chunk.vertices.size();
      ni += chunk.indices.size();
    }
    vertices.reserve(nv);
    indices.reserve(ni);
    for (const auto &chunk : chunks) {
      vertices.insert(vertices.end(), chunk.vertices.begin(),
                      chunk.vertices.end());
      indices.insert(indices.end(), chunk.indices.begin(), chunk.indices.end());
    }
    vertexSpan = vertices;
    indexSpan = indices;
  }
  const auto clusters = geometry::cluster(vertexSpan, indexSpan);
  auto nodes = geometry::hierarchy(clusters.meshlets);
  if (nodes.size() > maxRange_ / sizeof(Record))
    throw std::runtime_error("Camera geometry hierarchy exceeds device storage range");
  size_t nodeCapacity = nodes.size();
  if (lod_) {
    // A bounded append-only arena; no in-flight descriptor replacement or
    // whole-hierarchy recopy when a background candidate becomes available.
    const size_t available = maxRange_ / sizeof(Record) - nodeCapacity;
    nodeCapacity += std::min({size_t(16u * 1024u * 1024u / sizeof(Record)),
        available, geometry::hierarchyNodeCapacity((lod_->capacity - lod_->nextIndex) / 3 * 3)});
    lod_->nextNode = uint32_t(nodes.size());
    lod_->nodeCapacity = uint32_t(nodeCapacity);
  }
  auto next = allocate(std::max(size_t(1), nodeCapacity) * sizeof(Record),
                       VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true);
  if (!nodes.empty())
    std::memcpy(next.mapped, nodes.data(), nodes.size() * sizeof(Record));
  release(geometryBuffer_);
  geometryBuffer_ = next;
  geometryNodes_ = std::move(nodes);
  geometryNodeCapacity_ = uint32_t(nodeCapacity);
  for (auto &slot : slots_) {
    slot.planValid = false;
    slot.seedHistoryReady = false;
  }
}
uint32_t CameraWork::geometryRoot(const Draw &draw) const {
  if (geometryNodes_.empty() || draw.firstIndex % 3 || draw.indexCount % 3)
    return UINT32_MAX;
  for (unsigned c = 0; c < 3; ++c)
    if (!std::isfinite(draw.boundsMin[c]) ||
        !std::isfinite(draw.boundsMax[c]) ||
        draw.boundsMin[c] > draw.boundsMax[c])
      return UINT32_MAX;
  const uint64_t end = uint64_t(draw.firstIndex) + draw.indexCount;
  uint32_t root = 0;
  for (;;) {
    const auto &node = geometryNodes_[root];
    if (draw.firstIndex < node.range[0] ||
        end > uint64_t(node.range[0]) + node.range[1])
      return UINT32_MAX;
    if (node.range[3])
      return root;
    uint32_t child = root + 1;
    while (child < node.range[2]) {
      const auto &candidate = geometryNodes_[child];
      if (draw.firstIndex >= candidate.range[0] &&
          end <= uint64_t(candidate.range[0]) + candidate.range[1])
        break;
      child = candidate.range[2];
    }
    if (child == node.range[2])
      return root;
    root = child;
  }
}
} // namespace ovr::detail
