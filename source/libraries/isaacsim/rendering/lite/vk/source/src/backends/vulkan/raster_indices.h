// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/scene.h>
#include <algorithm>
#include <memory>
#include <optional>
#include <stdexcept>
#include <type_traits>
#include <vector>

namespace ovr::detail {
// Optional raster-only representation. firstIndex still addresses the original
// canonical uint32 stream; vertexOffset restores its global vertex addressing.
// Keeping logical positions and triangle/corner order preserves surface IDs.
struct RasterIndexRange {
  uint32_t firstIndex{}, indexCount{};
  int32_t vertexOffset{};
};
struct RasterIndexTable {
  std::vector<RasterIndexRange> ranges;
  uint64_t eligibleIndices{};

  // Arbitrary callers may submit overlapping or cross-chunk draws. Admit only
  // a whole triangle range contained in one immutable encoding range.
  std::optional<int32_t> baseVertex(uint32_t firstIndex, uint32_t indexCount) const {
    if (!indexCount || firstIndex % 3 || indexCount % 3)
      return std::nullopt;
    auto next = std::upper_bound(ranges.begin(), ranges.end(), firstIndex,
        [](uint32_t first, const RasterIndexRange &range) {
          return first < range.firstIndex;
        });
    if (next == ranges.begin())
      return std::nullopt;
    const auto &range = *--next;
    if (uint64_t(firstIndex) + indexCount > uint64_t(range.firstIndex) + range.indexCount)
      return std::nullopt;
    return range.vertexOffset;
  }
};

// Called once at geometry publication, never while updating instances. Public
// GeometryChunk indices address the concatenated vertices, not necessarily the
// chunk's own vertex span, so eligibility uses the actual referenced extrema.
inline std::shared_ptr<const RasterIndexTable>
makeRasterIndexTable(std::span<const GeometryChunk> chunks) {
  auto result = std::make_shared<RasterIndexTable>();
  uint32_t firstIndex = 0;
  for (const auto &chunk : chunks) {
    if (chunk.indices.size() > UINT32_MAX - firstIndex)
      throw std::length_error("Raster index table exceeds 32-bit index addressing");
    const auto count = uint32_t(chunk.indices.size());
    if (count && firstIndex % 3 == 0 && count % 3 == 0) {
      const auto [minimum, maximum] = std::minmax_element(chunk.indices.begin(), chunk.indices.end());
      if (*minimum <= uint32_t(INT32_MAX) && *maximum - *minimum <= UINT16_MAX) {
        result->ranges.push_back({firstIndex, count, int32_t(*minimum)});
        result->eligibleIndices += count;
      }
    }
    firstIndex += count;
  }
  return result;
}

// The uint32 specialization is the diagnostic width control: identical ranges,
// bases and command plans, changing only the raster index element width.
template<class Index>
void packRasterIndices(std::span<Index> destination,
                       std::span<const uint32_t> source, int32_t baseVertex) {
  static_assert(std::is_same_v<Index, uint16_t> || std::is_same_v<Index, uint32_t>);
  if (destination.size() != source.size() || baseVertex < 0)
    throw std::invalid_argument("Invalid raster index packing range");
  const auto base = uint32_t(baseVertex);
  for (size_t i = 0; i < source.size(); ++i) {
    if (source[i] < base || source[i] - base > UINT16_MAX)
      throw std::invalid_argument("Raster index outside admitted 16-bit range");
    destination[i] = Index(source[i] - base);
  }
}
} // namespace ovr::detail
