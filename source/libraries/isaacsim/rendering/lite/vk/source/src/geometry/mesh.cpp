// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <ovr/geometry.h>
#include <meshoptimizer.h>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numeric>
#include <stdexcept>

namespace ovr::geometry {
static_assert(offsetof(Vertex, position) == 0 && sizeof(Vertex) % sizeof(float) == 0 &&
              sizeof(Vertex) <= 256, "meshoptimizer bounds require a leading float3 position");
namespace {
constexpr size_t maxVertices = 64, maxTriangles = 124;
std::vector<uint32_t> triangleSources(std::span<const uint32_t> original,
                                      std::span<const uint32_t> reordered) {
  const size_t count = original.size() / 3;
  std::vector<uint32_t> sorted(count), used(count), result(count);
  std::iota(sorted.begin(), sorted.end(), 0u);
  const auto key = [](std::span<const uint32_t> indices, uint32_t triangle) {
    return std::array{indices[triangle * 3], indices[triangle * 3 + 1], indices[triangle * 3 + 2]};
  };
  std::sort(sorted.begin(), sorted.end(), [&](uint32_t a, uint32_t b) {
    const auto ka = key(original, a), kb = key(original, b);
    return ka != kb ? ka < kb : a < b;
  });
  for (uint32_t i = 0; i < count; ++i) {
    const auto triangle = key(reordered, i);
    const auto found = std::lower_bound(sorted.begin(), sorted.end(), triangle,
        [&](uint32_t j, const auto &value) { return key(original, j) < value; });
    if (found == sorted.end()) throw std::runtime_error("Geometry optimizer lost triangle identity");
    const size_t group = size_t(found - sorted.begin()), index = group + used[group]++;
    if (index >= count || key(original, sorted[index]) != triangle)
      throw std::runtime_error("Geometry optimizer changed triangle multiplicity or winding");
    result[i] = sorted[index];
  }
  return result;
}
MeshletData buildMeshlets(std::span<const Vertex> vertices, std::span<const uint32_t> indices) {
  MeshletData mesh;
  if (indices.empty()) return mesh;
  const size_t capacity = meshopt_buildMeshletsBound(indices.size(), maxVertices, maxTriangles);
  std::vector<meshopt_Meshlet> records(capacity);
  mesh.meshletVertices.resize(capacity * maxVertices);
  mesh.meshletTriangles.resize(capacity * maxTriangles * 3);
  const size_t count = meshopt_buildMeshletsScan(records.data(), mesh.meshletVertices.data(),
      mesh.meshletTriangles.data(), indices.data(), indices.size(), vertices.size(),
      maxVertices, maxTriangles);
  mesh.meshlets.reserve(count);
  uint32_t firstIndex = 0;
  for (size_t i = 0; i < count; ++i) {
    const auto &record = records[i];
    Meshlet result{firstIndex, record.triangle_count * 3, record.vertex_offset,
                   record.triangle_offset, record.vertex_count};
    result.lower.fill(INFINITY); result.upper.fill(-INFINITY);
    bool finite = true;
    for (uint32_t v = 0; v < record.vertex_count; ++v) {
      const auto &vertex = vertices[mesh.meshletVertices[record.vertex_offset + v]];
      for (unsigned c = 0; c < 3; ++c) {
        finite &= std::isfinite(vertex.position[c]);
        result.lower[c] = std::min(result.lower[c], vertex.position[c]);
        result.upper[c] = std::max(result.upper[c], vertex.position[c]);
      }
    }
    if (finite) {
      const auto bounds = meshopt_computeMeshletBounds(mesh.meshletVertices.data() + record.vertex_offset,
          mesh.meshletTriangles.data() + record.triangle_offset, record.triangle_count,
          vertices[0].position, vertices.size(), sizeof(Vertex));
      result.sphere = {bounds.center[0], bounds.center[1], bounds.center[2], bounds.radius};
      result.cone = {bounds.cone_axis[0], bounds.cone_axis[1], bounds.cone_axis[2], bounds.cone_cutoff};
      for (float value : result.sphere) finite &= std::isfinite(value);
      for (float value : result.cone) finite &= std::isfinite(value);
    }
    if (!finite) {
      result.lower = {1, 1, 1}; result.upper = {-1, -1, -1};
      result.sphere = {}; result.cone = {0, 0, 0, 1};
    }
    mesh.meshlets.push_back(result);
    firstIndex += result.indexCount;
  }
  if (count) {
    const auto &last = records[count - 1];
    mesh.meshletVertices.resize(last.vertex_offset + last.vertex_count);
    mesh.meshletTriangles.resize(last.triangle_offset + last.triangle_count * 3);
  }
  return mesh;
}
void validate(std::span<const Vertex> vertices, std::span<const uint32_t> indices) {
  if (vertices.size() > UINT32_MAX || indices.size() > UINT32_MAX || indices.size() % 3)
    throw std::invalid_argument("Geometry preparation requires 32-bit indexed triangles");
  for (uint32_t index : indices)
    if (index >= vertices.size()) throw std::invalid_argument("Geometry preparation index outside vertices");
}
} // namespace
size_t hierarchyNodeCapacity(size_t indexCount) {
  if (indexCount > UINT32_MAX || indexCount % 3)
    throw std::invalid_argument("Hierarchy capacity requires 32-bit triangles");
  if (!indexCount) return 0;
  return 2 * meshopt_buildMeshletsBound(indexCount, maxVertices, maxTriangles) - 1;
}
MeshletData cluster(std::span<const Vertex> vertices, std::span<const uint32_t> indices) {
  validate(vertices, indices);
  return buildMeshlets(vertices, indices);
}
Mesh prepare(std::span<const Vertex> vertices, std::span<const uint32_t> indices, Options options) {
  validate(vertices, indices);
  Mesh result;
  if (indices.empty()) return result;
  result.indices.assign(indices.begin(), indices.end());
  if (options.vertexCache) {
    meshopt_optimizeVertexCache(result.indices.data(), indices.data(), indices.size(), vertices.size());
    result.sourceTriangles = triangleSources(indices, result.indices);
  }
  result.vertices.resize(vertices.size());
  const size_t used = meshopt_optimizeVertexFetch(result.vertices.data(), result.indices.data(),
      result.indices.size(), vertices.data(), vertices.size(), sizeof(Vertex));
  result.vertices.resize(used);
  if (options.meshlets) result.clusters = buildMeshlets(result.vertices, result.indices);
  return result;
}
} // namespace ovr::geometry
