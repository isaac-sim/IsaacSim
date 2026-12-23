// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/geometry.h>
#include <optional>
#include <stop_token>

namespace ovr::geometry {
struct CoverageHierarchyOptions {
  uint32_t leafTriangles{256}, branching{4}, maxDepth{16};
  size_t inputBytes{64u << 20}, outputBytes{32u << 20}, scratchBytes{32u << 20};
};
struct CoverageHierarchy {
  // Spatially reordered source indices; no vertex or triangle-corner changes.
  // sourceTriangles maps each output triangle to its occurrence in the input
  // draw range, preserving identity even for coincident/duplicate triangles.
  std::vector<uint32_t> indices, sourceTriangles;
  // Existing stackless preorder ABI: first index, count, escape node, leaf flag.
  // Each parent's contiguous index range is exactly partitioned by its children.
  // Bounds contain the original vertices, not centroids or simplified positions.
  std::vector<HierarchyNode> nodes;
  size_t reservedBytes() const;
};
// Build reusable source groups for aggregate capture/selection. This does not
// simplify geometry, prepare materials or authorize an approximation. One call
// covers one material/draw range; never merge different per-face bindings.
// Inputs remain immutable and alive until return. Only referenced positions
// are inspected; other vertex attributes are shared with the original geometry.
// Results use local source-vertex addressing. Triangle order can change depth
// ties; consumers retain sourceTriangles when original identity is required.
//
// Deterministic balanced centroid partitions, with source order within leaves.
// maxDepth can produce larger terminal groups than leafTriangles. Invalid
// options/indices/nonfinite referenced positions throw invalid_argument; storage
// limits throw length_error. Input, retained output and explicit scratch are
// bounded separately. Cancellation is observed between partition/sort calls and
// during scans; empty/cancelled input returns nullopt. No GPU/SDK dependencies.
std::optional<CoverageHierarchy> prepareCoverageHierarchy(
    std::span<const Vertex>,std::span<const uint32_t>,CoverageHierarchyOptions = {},
    std::stop_token = {});
} // namespace ovr::geometry
