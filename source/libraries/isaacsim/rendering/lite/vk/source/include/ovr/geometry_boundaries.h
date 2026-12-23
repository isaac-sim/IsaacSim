// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstddef>
#include <cstdint>
#include <optional>
#include <ovr/scene.h>
#include <span>
#include <stop_token>
#include <vector>

namespace ovr::geometry {
// Ranges reference vertices of one authored mesh, before material partitions
// become independent geometry owners. Disjoint ranges may share a partition.
struct PartitionVertexRange {
  uint32_t first{}, count{}, partition{};
};
// One byte per source position: 1 when that exact position occurs in different
// partitions, including duplicated attribute-seam vertices and overlapping
// face assignments. Signed zero compares equal. Unused positions remain zero.
// These are mandatory shared-boundary constraints, not contour eligibility or
// a certificate that geometry can be approximated. Never mix unrelated meshes.
// nullopt means cancellation, nonfinite referenced positions or insufficient
// temporary storage; retain strict boundary behavior in that case. Invalid
// dimensions/ranges throw invalid_argument. The byte budget includes the result
// and sorted records, excluding caller storage and the sorting stack. Sorting
// itself is not interruptible; cancellation is checked around it and in loops.
std::optional<std::vector<uint8_t>>
partitionBoundaryLocks(std::span<const float> positions,
                       std::span<const PartitionVertexRange> ranges,
                       size_t temporaryBytes = 64u * 1024u * 1024u,
                       std::stop_token stop = {});
// Preserve shared-position constraints after vertex welding, material-input
// conversion and fetch reordering. Positions must remain unchanged. An empty
// source mask returns an empty result (the known, unconstrained case).
std::vector<uint8_t> remapBoundaryLocks(std::span<const float> sourcePositions,
                                        std::span<const uint8_t> sourceLocks,
                                        std::span<const Vertex> vertices);
// Additional locks for a draw subrange of one retained owner. Indices use the
// owner's vertexBase addressing. Positions used inside and outside the range
// remain fixed, including attribute-seam duplicates. nullopt leaves the range
// unqualified for contour relaxation. The budget includes remap, usage and result.
std::optional<std::vector<uint8_t>> rangeBoundaryLocks(
    std::span<const Vertex> vertices, std::span<const uint32_t> indices,
    uint32_t firstIndex, uint32_t indexCount, uint32_t vertexBase,
    size_t temporaryBytes, std::stop_token stop = {});
} // namespace ovr::geometry
