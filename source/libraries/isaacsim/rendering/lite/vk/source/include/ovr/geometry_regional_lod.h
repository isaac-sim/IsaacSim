// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <optional>
#include <ovr/scene.h>
#include <stop_token>
#include <vector>

namespace ovr::geometry {
// Portable GPU records, with local offsets until publication. Spheres are in
// object space; error is a combined geometry/attribute estimate, not a strict
// displacement or coverage bound. Aggregate includes accumulated dilation
// displacement; FLT_MAX retains detail for terminal groups or saturated error.
struct alignas(16) LodRegionGroup {
  std::array<float, 4> sphere{};
  float error{};
  uint32_t firstCluster{}, clusterCount{}, depth{};
};
struct alignas(16) LodRegionCluster {
  std::array<float, 4> sphere{};
  uint32_t firstVertex{}, vertexCount{}, firstTriangleWord{}, triangleCount{};
  uint32_t group{}, refinedGroup{UINT32_MAX}, reserved0{}, reserved1{};
};
struct alignas(16) LodRegionNode {
  std::array<float, 4> sphere{};
  float error{};
  uint32_t firstChild{}, childCount{}, group{UINT32_MAX};
};
static_assert(sizeof(LodRegionGroup) == 32 && sizeof(LodRegionCluster) == 48 &&
              sizeof(LodRegionNode) == 32);

// A vertex reference with bit 31 clear addresses the original Vertex buffer.
// With bit 31 set it addresses derivedPositions; attributes still come from
// that record's original source vertex. No 8-bit-storage GPU feature is needed.
inline constexpr uint32_t regionalDerivedVertex = 0x80000000u;
struct alignas(16) LodRegionPosition {
  std::array<float, 3> position{};
  uint32_t sourceVertex{};
};
static_assert(sizeof(LodRegionPosition) == 16);

struct RegionalLod {
  // Each cluster has <=128 vertices and <=128 triangles. Local corner indices
  // are packed four per uint32, least-significant byte first. Each cluster
  // starts at a word boundary; unused bytes are zero. Vertex references are in
  // first-use order and may share derived positions across clusters/levels.
  std::vector<uint32_t> triangleWords, vertexReferences;
  std::vector<LodRegionPosition> derivedPositions;
  std::vector<LodRegionGroup> groups;
  std::vector<LodRegionCluster> clusters;
  // Eight-way spatial forest; the first levelCount nodes are its roots.
  std::vector<LodRegionNode> nodes;
  uint32_t levelCount{};
  size_t reservedBytes() const;
};
enum class RegionalLodPolicy {
  Surface,  // Locked boundaries; source positions and unclamped errors.
  Aggregate, // Experimental coverage approximation; snapshots dilated positions.
  Contour // Internal qualification candidate; source positions, selected borders.
};
struct RegionalContourOptions {
  // Fraction of 2 * component area / boundary perimeter, not screen error.
  double widthFraction{0.03};
  size_t scratchBytes{64u * 1024u * 1024u};
  size_t distanceTests{8u * 1024u * 1024u};
};
struct RegionalLodOptions {
  size_t inputBytes{64u * 1024u * 1024u};
  size_t outputBytes{32u * 1024u * 1024u};
  RegionalLodPolicy policy{RegionalLodPolicy::Surface};
  RegionalContourOptions contour{};
};
struct RegionalBoundaryConstraints {
  // All external peer constraints for this input range are known. The queue
  // derives additional peer locks for a subrange of a retained owner. Unknown
  // ownership falls back to Surface when Contour is requested.
  bool ownershipKnown{};
  // Empty means no additional locks. Otherwise one 0/1 byte per source vertex.
  // Welded duplicates and position-equivalent attribute seams share locks.
  std::span<const uint8_t> protectedVertices{};
};
// Build a regional simplification DAG and spatial forest.
// Uses the pinned meshoptimizer clusterlod implementation without rewriting it.
// Surface locks open/nonmanifold boundaries, protects color/UV discontinuities,
// and disables sloppy simplification, attribute-error clamping and dilation.
// Contour is a private qualification candidate: it relaxes eligible oriented
// disk boundaries within a width-relative tolerance, retains explicit peer
// locks and uses the same source-position/attribute/error model as Surface.
// Unknown ownership, unsupported topology or exhausted contour budgets keeps
// strict locks. Its geometric tolerance is not a projected-coverage guarantee.
// Aggregate enables those three approximations and does not lock open borders.
// Its selection error adds accumulated displacement across immutable fine/coarse
// snapshots; projection bounds enclose both. This does not qualify coverage or
// turn the upstream approximation estimate into a strict surface-error bound.
// It requires caller admission/coverage qualification; never apply to arbitrary
// solids, fences or authored openings. No policy changes the input.
// Retain original geometry for exact/debug modes, picking and unsupported data.
// Never combine different material ranges in one preparation call.
//
// For a consistent projected-error predicate refine(group), emit a cluster iff
// refine(cluster.group) && (refinedGroup is absent || !refine(refinedGroup)).
// Terminal groups always refine. A forest node whose projected maximum error
// is acceptable can be skipped. Bounds/camera failures must retain detail.
//
// nullopt means empty input or cancellation. Invalid input throws
// invalid_argument; exceeded storage limits throw length_error. Limits bound
// input span bytes and retained output capacities, not all temporary
// allocations inside meshoptimizer. Cancellation is observed between phases and
// group callbacks; upstream library calls themselves are not interruptible.
// Input remains immutable/alive throughout preparation. The result references
// this source geometry generation; retain it until all derived draws retire.
std::optional<RegionalLod> prepareRegionalLod(std::span<const Vertex>,
                                              std::span<const uint32_t>,
                                              RegionalLodOptions = {},
                                              std::stop_token = {},
                                              RegionalBoundaryConstraints = {});
} // namespace ovr::geometry
