// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <limits>
#include <meshoptimizer.h>
#include <ovr/geometry_boundaries.h>
#include <stdexcept>

namespace ovr::geometry {
namespace {
std::array<uint32_t, 3> positionKey(const float *p) {
  std::array<uint32_t, 3> key{};
  for (unsigned axis = 0; axis < 3; ++axis) {
    if (!std::isfinite(p[axis]))
      throw std::invalid_argument("Nonfinite boundary position");
    key[axis] = p[axis] == 0 ? 0 : std::bit_cast<uint32_t>(p[axis]);
  }
  return key;
}
} // namespace
std::optional<std::vector<uint8_t>>
rangeBoundaryLocks(std::span<const Vertex> vertices,
                   std::span<const uint32_t> indices, uint32_t firstIndex,
                   uint32_t indexCount, uint32_t vertexBase,
                   size_t temporaryBytes, std::stop_token stop) {
  if (vertices.size() > UINT32_MAX || firstIndex > indices.size() ||
      indexCount > indices.size() - firstIndex)
    throw std::invalid_argument("Invalid material range boundary input");
  // Conservative allowance for our three arrays and the pinned meshoptimizer
  // position hash table (fewer than four uint32 buckets per source vertex).
  if (stop.stop_requested() || temporaryBytes < 256 ||
      vertices.size() > (temporaryBytes - 256) / 32)
    return std::nullopt;
  std::vector<uint32_t> positions(vertices.size());
  if (!vertices.empty())
    meshopt_generatePositionRemap(positions.data(), vertices[0].position,
                                  vertices.size(), sizeof(Vertex));
  if (stop.stop_requested())
    return std::nullopt;
  std::vector<uint8_t> usage(vertices.size());
  const uint64_t end = uint64_t(firstIndex) + indexCount;
  for (size_t i = 0; i < indices.size(); ++i) {
    if ((i & 4095u) == 0 && stop.stop_requested())
      return std::nullopt;
    if (indices[i] < vertexBase ||
        uint64_t(indices[i]) - vertexBase >= vertices.size())
      throw std::invalid_argument(
          "Material range references another geometry owner");
    usage[positions[indices[i] - vertexBase]] |=
        i >= firstIndex && i < end ? 1 : 2;
  }
  std::vector<uint8_t> result(vertices.size());
  for (size_t i = 0; i < vertices.size(); ++i) {
    if ((i & 4095u) == 0 && stop.stop_requested())
      return std::nullopt;
    result[i] = usage[positions[i]] == 3;
  }
  return result;
}
std::vector<uint8_t> remapBoundaryLocks(std::span<const float> sourcePositions,
                                        std::span<const uint8_t> sourceLocks,
                                        std::span<const Vertex> vertices) {
  if (sourceLocks.empty())
    return {};
  if (sourcePositions.size() % 3 ||
      sourceLocks.size() != sourcePositions.size() / 3)
    throw std::invalid_argument("Boundary mask differs from source positions");
  std::vector<std::array<uint32_t, 3>> protectedPositions;
  for (size_t i = 0; i < sourceLocks.size(); ++i) {
    if (sourceLocks[i] > 1)
      throw std::invalid_argument("Invalid boundary lock");
    if (sourceLocks[i])
      protectedPositions.push_back(positionKey(sourcePositions.data() + 3 * i));
  }
  if (protectedPositions.empty())
    return {};
  std::sort(protectedPositions.begin(), protectedPositions.end());
  protectedPositions.erase(
      std::unique(protectedPositions.begin(), protectedPositions.end()),
      protectedPositions.end());
  std::vector<uint8_t> result(vertices.size());
  for (size_t i = 0; i < vertices.size(); ++i)
    result[i] =
        std::binary_search(protectedPositions.begin(), protectedPositions.end(),
                           positionKey(vertices[i].position));
  return result;
}
std::optional<std::vector<uint8_t>>
partitionBoundaryLocks(std::span<const float> positions,
                       std::span<const PartitionVertexRange> ranges,
                       size_t temporaryBytes, std::stop_token stop) {
  if (positions.size() % 3 || positions.size() / 3 > UINT32_MAX)
    throw std::invalid_argument(
        "Boundary constraints require 32-bit positions");
  const size_t vertices = positions.size() / 3;
  struct Record {
    std::array<uint32_t, 3> position;
    uint32_t vertex, partition;
  };
  size_t count = 0;
  for (const auto &range : ranges) {
    if (uint64_t(range.first) + range.count > vertices)
      throw std::invalid_argument("Boundary partition outside source mesh");
    if (range.count > std::numeric_limits<size_t>::max() - count)
      return std::nullopt;
    count += range.count;
  }
  if (stop.stop_requested() || vertices > temporaryBytes ||
      count > (temporaryBytes - vertices) / sizeof(Record))
    return std::nullopt;
  std::vector<Record> records;
  records.reserve(count);
  for (const auto &range : ranges) {
    for (uint32_t i = 0; i < range.count; ++i) {
      if ((i & 4095u) == 0 && stop.stop_requested())
        return std::nullopt;
      const uint32_t vertex = range.first + i;
      Record record{{}, vertex, range.partition};
      for (unsigned axis = 0; axis < 3; ++axis) {
        const float value = positions[size_t(vertex) * 3 + axis];
        if (!std::isfinite(value))
          return std::nullopt;
        record.position[axis] = value == 0 ? 0 : std::bit_cast<uint32_t>(value);
      }
      records.push_back(record);
    }
  }
  std::sort(
      records.begin(), records.end(),
      [](const Record &a, const Record &b) { return a.position < b.position; });
  if (stop.stop_requested())
    return std::nullopt;
  std::vector<uint8_t> locks(vertices);
  for (size_t first = 0; first < records.size();) {
    if (stop.stop_requested())
      return std::nullopt;
    size_t last = first + 1;
    bool shared = false;
    while (last < records.size() &&
           records[last].position == records[first].position) {
      if ((last & 4095u) == 0 && stop.stop_requested())
        return std::nullopt;
      shared |= records[last].partition != records[first].partition;
      ++last;
    }
    if (shared)
      for (size_t i = first; i < last; ++i) {
        if ((i & 4095u) == 0 && stop.stop_requested())
          return std::nullopt;
        locks[records[i].vertex] = 1;
      }
    first = last;
  }
  return locks;
}
} // namespace ovr::geometry
