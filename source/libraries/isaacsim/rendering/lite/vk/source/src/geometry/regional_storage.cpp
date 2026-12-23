// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "regional_storage.h"
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <meshoptimizer.h>

namespace ovr::geometry {
size_t RegionalLod::reservedBytes() const {
  return triangleWords.capacity() * sizeof(uint32_t) +
         vertexReferences.capacity() * sizeof(uint32_t) +
         derivedPositions.capacity() * sizeof(LodRegionPosition) +
         groups.capacity() * sizeof(LodRegionGroup) +
         clusters.capacity() * sizeof(LodRegionCluster) +
         nodes.capacity() * sizeof(LodRegionNode);
}
namespace detail {
void includeRegionalSphere(std::array<float, 4> &parent,
                           const std::array<float, 4> &child) {
  double squared = 0;
  for (unsigned axis = 0; axis < 3; ++axis) {
    const double d = double(parent[axis]) - child[axis];
    squared += d * d;
  }
  const double radius =
      std::max(double(parent[3]), std::sqrt(squared) + child[3]);
  float rounded = float(radius);
  if (double(rounded) < radius)
    rounded = std::nextafter(rounded, std::numeric_limits<float>::infinity());
  if (!std::isfinite(rounded))
    throw std::invalid_argument("Regional bounds exceed float range");
  parent[3] = rounded;
}
RegionalStorage::RegionalStorage(RegionalLod &result, size_t limit,
                                 std::span<const Vertex> original,
                                 std::span<const uint32_t> source, bool derived)
    : result_(result), limit_(limit), original_(original), source_(source) {
  if (derived)
    last_.assign(source.begin(), source.end());
}
uint32_t RegionalStorage::reference(uint32_t vertex, const Vertex &current) {
  const auto source = source_[vertex];
  if (!std::memcmp(current.position, original_[source].position, 12))
    return source;
  if (last_.empty())
    throw std::runtime_error("Surface LOD moved a source position");
  auto &last = last_[vertex];
  if (last & regionalDerivedVertex) {
    const auto &saved = result_.derivedPositions[last & ~regionalDerivedVertex];
    if (!std::memcmp(current.position, saved.position.data(), 12))
      return last;
  }
  if (result_.derivedPositions.size() >= regionalDerivedVertex)
    throw std::length_error("Regional LOD position addressing limit");
  reserveRegional(result_.derivedPositions, result_.derivedPositions.size() + 1,
                  result_, limit_);
  last = uint32_t(result_.derivedPositions.size()) | regionalDerivedVertex;
  result_.derivedPositions.push_back(
      {{current.position[0], current.position[1], current.position[2]},
       source});
  return last;
}
void RegionalStorage::append(LodRegionCluster &cluster,
                             std::span<const uint32_t> indices,
                             std::span<const Vertex> current) {
  if (indices.empty() || indices.size() > 384 || indices.size() % 3)
    throw std::runtime_error("Invalid regional cluster triangles");
  // Reuse meshoptimizer's first-use remapping rather than maintaining another
  // meshlet indexer. Capacity covers every corner even for malformed input;
  // accepted upstream clusters are limited to 128 unique vertices.
  std::array<uint32_t, 384> vertices{};
  std::array<unsigned char, 384> corners{};
  std::array<uint32_t, 96> words{};
  const auto count = meshopt_extractMeshletIndices(
      vertices.data(), corners.data(), indices.data(), indices.size());
  if (!count || count > 128)
    throw std::runtime_error("Regional cluster exceeds 128 vertices");
  double radius = cluster.sphere[3];
  for (size_t i = 0; i < count; ++i) {
    const uint32_t id = vertices[i];
    if (id >= current.size() || id >= source_.size())
      throw std::runtime_error("Invalid regional cluster vertex");
    double squared = 0;
    for (unsigned axis = 0; axis < 3; ++axis) {
      const float p = current[id].position[axis];
      if (!std::isfinite(p))
        throw std::invalid_argument("Nonfinite derived regional position");
      const double d = double(p) - cluster.sphere[axis];
      squared += d * d;
    }
    radius = std::max(radius, std::sqrt(squared));
  }
  for (size_t i = 0; i < indices.size(); ++i)
    words[i / 4] |= uint32_t(corners[i]) << ((i % 4) * 8);
  const size_t wordCount = (indices.size() + 3) / 4;
  // A native source-index page expands each packed word to four indices.
  // Align cluster starts to whole triangles so adjacent selected clusters can
  // share a draw; zero padding becomes degenerate triangles between clusters.
  const size_t padding = (3 - result_.triangleWords.size() % 3) % 3;
  if (wordCount + padding > UINT32_MAX - result_.triangleWords.size() ||
      count > UINT32_MAX - result_.vertexReferences.size())
    throw std::length_error("Regional LOD cluster addressing limit");
  reserveRegional(result_.triangleWords,
                  result_.triangleWords.size() + padding + wordCount, result_,
                  limit_);
  reserveRegional(result_.vertexReferences,
                  result_.vertexReferences.size() + count, result_, limit_);
  result_.triangleWords.resize(result_.triangleWords.size() + padding, 0);
  cluster.firstTriangleWord = uint32_t(result_.triangleWords.size());
  cluster.triangleCount = uint32_t(indices.size() / 3);
  cluster.firstVertex = uint32_t(result_.vertexReferences.size());
  cluster.vertexCount = uint32_t(count);
  float rounded = float(radius);
  if (double(rounded) < radius)
    rounded = std::nextafter(rounded, std::numeric_limits<float>::infinity());
  if (!std::isfinite(rounded))
    throw std::invalid_argument("Derived regional bounds exceed float range");
  cluster.sphere[3] = rounded;
  result_.triangleWords.insert(result_.triangleWords.end(), words.begin(),
                               words.begin() + wordCount);
  for (uint32_t i = 0; i < count; ++i)
    result_.vertexReferences.push_back(
        reference(vertices[i], current[vertices[i]]));
}
} // namespace detail
} // namespace ovr::geometry
