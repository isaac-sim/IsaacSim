// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "lod_input.h"
#include <cmath>
#include <cstddef>
#include <meshoptimizer.h>
#include <stdexcept>

namespace ovr::geometry::detail {
static_assert(sizeof(Vertex) == 11 * sizeof(float) &&
              offsetof(Vertex, position) == 0 &&
              offsetof(Vertex, color) == 3 * sizeof(float) &&
              offsetof(Vertex, normal) == 6 * sizeof(float) &&
              offsetof(Vertex, uv) == 9 * sizeof(float));
bool validateLodInput(std::span<const Vertex> vertices,
                      std::span<const uint32_t> indices, std::stop_token stop) {
  if (vertices.size() > UINT32_MAX || indices.size() > UINT32_MAX ||
      indices.size() % 3)
    throw std::invalid_argument("LOD requires 32-bit triangle geometry");
  if (stop.stop_requested())
    return false;
  for (size_t i = 0; i < indices.size(); ++i) {
    if ((i & 4095) == 0 && stop.stop_requested())
      return false;
    if (indices[i] >= vertices.size())
      throw std::invalid_argument("LOD index outside vertices");
  }
  for (size_t i = 0; i < vertices.size(); ++i) {
    if ((i & 4095) == 0 && stop.stop_requested())
      return false;
    const auto &v = vertices[i];
    for (float f : v.position)
      if (!std::isfinite(f))
        throw std::invalid_argument("LOD requires finite positions");
    for (float f : v.color)
      if (!std::isfinite(f))
        throw std::invalid_argument("LOD requires finite colors");
    for (float f : v.normal)
      if (!std::isfinite(f))
        throw std::invalid_argument("LOD requires finite normals");
    for (float f : v.uv)
      if (!std::isfinite(f))
        throw std::invalid_argument("LOD requires finite UVs");
  }
  return !stop.stop_requested();
}
std::optional<LodInput> weldLodInput(std::span<const Vertex> vertices,
                                     std::span<const uint32_t> indices,
                                     std::stop_token stop,
                                     std::span<const uint8_t> protectedVertices) {
  if (!protectedVertices.empty() && protectedVertices.size() != vertices.size())
    throw std::invalid_argument("LOD boundary mask differs from vertices");
  for (uint8_t value : protectedVertices)
    if (value > 1) throw std::invalid_argument("Invalid LOD boundary lock");
  if (!validateLodInput(vertices, indices, stop))
    return std::nullopt;
  LodInput result;
  if (indices.empty())
    return result;
  std::vector<uint32_t> remap(vertices.size());
  const size_t count = meshopt_generateVertexRemap(
      remap.data(), indices.data(), indices.size(), vertices.data(),
      vertices.size(), sizeof(Vertex));
  if (stop.stop_requested())
    return std::nullopt;
  result.vertices.resize(count);
  result.indices.resize(indices.size());
  result.source.resize(count);
  if (!protectedVertices.empty()) result.protectedVertices.resize(count);
  meshopt_remapVertexBuffer(result.vertices.data(), vertices.data(),
                            vertices.size(), sizeof(Vertex), remap.data());
  meshopt_remapIndexBuffer(result.indices.data(), indices.data(),
                           indices.size(), remap.data());
  for (size_t i = vertices.size(); i-- > 0;)
    if (remap[i] != UINT32_MAX) {
      result.source[remap[i]] = uint32_t(i);
      if (!protectedVertices.empty())
        result.protectedVertices[remap[i]] |= protectedVertices[i];
    }
  if (stop.stop_requested())
    return std::nullopt;
  const float scale =
      meshopt_simplifyScale(result.vertices[0].position, count, sizeof(Vertex));
  if (!std::isfinite(scale))
    throw std::invalid_argument("LOD extent exceeds float range");
  return result;
}
} // namespace ovr::geometry::detail
