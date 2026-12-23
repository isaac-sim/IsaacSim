// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovr/scene.h>
#include <vector>

namespace ovr::geometry {
struct Meshlet {
  // firstIndex/indexCount address Mesh::indices in unchanged triangle order.
  // The compact stream indexes meshletVertices using one byte per corner.
  uint32_t firstIndex{}, indexCount{}, vertexOffset{}, triangleOffset{}, vertexCount{};
  std::array<float, 3> lower{1, 1, 1}, upper{-1, -1, -1};
  // Object-space center/radius and normal-cone axis/cutoff. Cone cutoff 1
  // disables rejection. Invalid bounds must retain the cluster.
  std::array<float, 4> sphere{}, cone{0, 0, 0, 1};
};
struct Options {
  // Cache ordering changes primitive submission order, including depth ties.
  // Fetch-only ordering preserves every triangle and corner in source order.
  bool vertexCache = false;
  bool meshlets = false;
};
struct MeshletData {
  std::vector<Meshlet> meshlets;
  std::vector<uint32_t> meshletVertices;
  std::vector<uint8_t> meshletTriangles;
};
// Build clusters without changing vertex storage or triangle order.
MeshletData cluster(std::span<const Vertex>, std::span<const uint32_t>);
// Stackless preorder bounds in unchanged triangle order. range contains first
// index, index count, escape node and leaf flag. Indices/nodes are local to this
// hierarchy until a publisher relocates them; invalid bounds fail open.
struct HierarchyNode {
  std::array<float, 4> lower{}, upper{};
  std::array<uint32_t, 4> range{};
};
static_assert(sizeof(HierarchyNode) == 48);
std::vector<HierarchyNode> hierarchy(std::span<const Meshlet>);
// Conservative allocation bound for cluster() followed by hierarchy().
size_t hierarchyNodeCapacity(size_t indexCount);
struct Mesh {
  std::vector<Vertex> vertices;
  std::vector<uint32_t> indices;
  // Optimized triangle -> input triangle. Empty means identity. Duplicate
  // triangles retain their occurrence order; corners are never rotated.
  std::vector<uint32_t> sourceTriangles;
  MeshletData clusters;
};
// Inputs are one mesh with local indices. Attribute bytes and seams are
// preserved exactly; unreferenced vertices are removed. No input mutation.
// Meshlets use up to 64 vertices and 124 triangles in stable triangle order.
Mesh prepare(std::span<const Vertex>, std::span<const uint32_t>, Options = {});
} // namespace ovr::geometry
