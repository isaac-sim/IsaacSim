// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <new>
#include <ovr/geometry_regional_lod.h>
#include <span>
#include <vector>

namespace ovr::detail {
// Cold publication metadata only. Work seeds every LOD-level root together;
// refinedGroup is a selection predicate, not another traversal edge. One round
// processes one spatial node, so the longest root-to-leaf node count suffices
// for every camera/error/HiZ outcome. Unproven or deeper graphs retain the
// existing schedule and its final incomplete-request fallback.
inline uint32_t regionalTraversalRounds(
    std::span<const geometry::LodRegionNode> nodes, uint32_t roots,
    size_t groups) try {
  constexpr uint32_t fallback = 32;
  if (!roots || roots > 128 || roots > nodes.size() ||
      nodes.size() > UINT32_MAX || !groups)
    return fallback;
  // 0 is unvisited, 255 is on the current path, 1..31 are proven heights.
  // The recursion is bounded independently of malformed/cyclic input.
  std::vector<uint8_t> heights(nodes.size());
  const auto height = [&](auto&& visit, uint32_t index,
                          uint32_t pathLength) -> uint32_t {
    if (index >= nodes.size() || pathLength >= fallback || heights[index] == 255)
      return fallback;
    if (heights[index]) return heights[index];
    heights[index] = 255;
    const auto& node = nodes[index];
    uint32_t result = 1;
    if (node.group != UINT32_MAX) {
      if (node.group >= groups) return fallback;
    } else {
      if (!node.childCount || node.childCount > 8 ||
          node.firstChild > nodes.size() ||
          node.childCount > nodes.size() - node.firstChild)
        return fallback;
      for (uint32_t i = 0; i < node.childCount; ++i) {
        const auto child = visit(visit, node.firstChild + i, pathLength + 1);
        if (child >= fallback - 1) return fallback;
        result = std::max(result, child + 1);
      }
    }
    heights[index] = uint8_t(result);
    return result;
  };
  uint32_t result = 1;
  for (uint32_t root = 0; root < roots; ++root) {
    result = std::max(result, height(height, root, 1));
    if (result == fallback) break;
  }
  return result;
} catch (const std::bad_alloc&) {
  // Optional metadata must not prevent an otherwise valid publication.
  return 32;
}
} // namespace ovr::detail
