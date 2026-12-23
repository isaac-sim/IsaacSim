// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <ovr/geometry_regional_lod.h>
#include <stdexcept>

namespace ovr::geometry::detail {
template <class T>
void reserveRegional(std::vector<T> &values, size_t count, RegionalLod &result,
                     size_t limit) {
  if (count <= values.capacity())
    return;
  const size_t used = result.reservedBytes();
  if (used > limit)
    throw std::length_error("Regional LOD output limit");
  const size_t available = (limit - used) / sizeof(T);
  if (count - values.capacity() > available)
    throw std::length_error("Regional LOD output limit");
  values.reserve(
      std::min(values.capacity() + available,
               std::max(count, std::max(size_t(8), values.capacity() * 2))));
  if (result.reservedBytes() > limit)
    throw std::length_error("Regional LOD output allocation limit");
}

// Outward-rounded sphere union, retaining the parent's center.
void includeRegionalSphere(std::array<float, 4> &parent,
                           const std::array<float, 4> &child);

// Snapshots only changed positions. The last reference per welded source vertex
// shares a version across clusters without an unbounded hash table of versions.
class RegionalStorage {
public:
  RegionalStorage(RegionalLod &, size_t limit, std::span<const Vertex> original,
                  std::span<const uint32_t> source, bool derived);
  void append(LodRegionCluster &, std::span<const uint32_t> indices,
              std::span<const Vertex> current);

private:
  uint32_t reference(uint32_t vertex, const Vertex &current);
  RegionalLod &result_;
  size_t limit_;
  std::span<const Vertex> original_;
  std::span<const uint32_t> source_;
  std::vector<uint32_t> last_;
};
} // namespace ovr::geometry::detail
