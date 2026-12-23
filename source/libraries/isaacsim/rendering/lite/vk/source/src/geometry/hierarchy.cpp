// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include <ovr/geometry.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace ovr::geometry {
std::vector<HierarchyNode> hierarchy(std::span<const Meshlet> clusters) {
  std::vector<HierarchyNode> nodes;
  if (clusters.empty()) return nodes;
  if (clusters.size() > UINT32_MAX / 2)
    throw std::length_error("Geometry hierarchy exceeds 32-bit node addressing");
  uint64_t next = clusters.front().firstIndex;
  for (const auto &cluster : clusters) {
    if (!cluster.indexCount || cluster.indexCount % 3 || cluster.firstIndex % 3 ||
        cluster.firstIndex != next || next + cluster.indexCount > UINT32_MAX)
      throw std::invalid_argument("Hierarchy requires contiguous triangle clusters");
    next += cluster.indexCount;
  }
  nodes.reserve(clusters.size() * 2 - 1);
  const auto build = [&](auto &&self, size_t first, size_t count) -> uint32_t {
    const auto at = uint32_t(nodes.size());
    nodes.emplace_back();
    HierarchyNode node;
    const auto &a = clusters[first], &b = clusters[first + count - 1];
    node.range = {a.firstIndex, b.firstIndex + b.indexCount - a.firstIndex,
                  0, uint32_t(count == 1)};
    std::copy(a.lower.begin(), a.lower.end(), node.lower.begin());
    std::copy(a.upper.begin(), a.upper.end(), node.upper.begin());
    const auto merge = [&](const auto &lower, const auto &upper) {
      for (unsigned c = 0; c < 3; ++c) {
        if (!std::isfinite(lower[c]) || !std::isfinite(upper[c]) || lower[c] > upper[c]) {
          node.lower[c] = node.upper[c] = std::numeric_limits<float>::quiet_NaN();
        } else {
          node.lower[c] = std::min(node.lower[c], lower[c]);
          node.upper[c] = std::max(node.upper[c], upper[c]);
        }
      }
    };
    merge(a.lower, a.upper);
    if (count > 1) {
      const size_t stride = (count + 7) / 8;
      for (size_t offset = 0; offset < count; offset += stride) {
        const auto child = self(self, first + offset, std::min(stride, count - offset));
        merge(nodes[child].lower, nodes[child].upper);
      }
    }
    node.range[2] = uint32_t(nodes.size());
    nodes[at] = node;
    return at;
  };
  build(build, 0, clusters.size());
  nodes.shrink_to_fit();
  return nodes;
}
} // namespace ovr::geometry
