// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "source_ranges.h"
#include <algorithm>
#include <stdexcept>

namespace ovr::detail {
GeometrySources::GeometrySources(std::span<const GeometryChunk> chunks,
                                 size_t borrowedBytes) {
  ranges_.reserve(chunks.size());
  size_t vertex = 0, index = 0, copied = 0;
  for (const auto& chunk : chunks) {
    if (chunk.vertices.size() > UINT32_MAX - vertex ||
        chunk.indices.size() > UINT32_MAX - index)
      throw std::invalid_argument("Geometry source exceeds 32-bit addressing");
    auto owner = chunk.owner;
    if (!chunk.boundaryLocks.empty() &&
        (!chunk.boundaryOwnershipKnown || chunk.boundaryLocks.size() != chunk.vertices.size()))
      throw std::invalid_argument("Invalid geometry boundary provenance");
    if (owner && (chunk.vertices.data() != owner->vertices.data() ||
                  chunk.vertices.size() != owner->vertices.size() ||
                  chunk.indices.data() != owner->indices.data() ||
                  chunk.indices.size() != owner->indices.size() ||
                  chunk.boundaryOwnershipKnown != owner->boundaryOwnershipKnown ||
                  chunk.boundaryLocks.data() != owner->boundaryLocks.data() ||
                  chunk.boundaryLocks.size() != owner->boundaryLocks.size()))
      owner.reset();
    const size_t bytes = chunk.vertices.size_bytes() + chunk.indices.size_bytes() +
                         chunk.boundaryLocks.size_bytes();
    if (!owner && bytes <= borrowedBytes - copied) {
      owner = std::make_shared<const GeometryStorage>(GeometryStorage{
          {chunk.vertices.begin(), chunk.vertices.end()},
          {chunk.indices.begin(), chunk.indices.end()}, chunk.boundaryOwnershipKnown,
          {chunk.boundaryLocks.begin(), chunk.boundaryLocks.end()}});
      copied += bytes;
    }
    ranges_.push_back({uint32_t(vertex), uint32_t(index),
                       uint32_t(chunk.indices.size()), std::move(owner)});
    vertex += chunk.vertices.size();
    index += chunk.indices.size();
  }
}
const GeometrySources::Range* GeometrySources::find(uint32_t first, uint32_t count) const {
  if (!count) return nullptr;
  auto source = std::upper_bound(ranges_.begin(), ranges_.end(), first,
      [](uint32_t value, const Range& range) { return value < range.index; });
  if (source == ranges_.begin()) return nullptr;
  --source;
  return source->owner && uint64_t(first) + count <= uint64_t(source->index) + source->count
      ? &*source : nullptr;
}
} // namespace ovr::detail
