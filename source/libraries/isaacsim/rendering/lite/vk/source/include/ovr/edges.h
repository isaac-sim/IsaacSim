// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/scene.h>
#include <vector>

namespace ovr::geometry {
enum class EdgeMode { Unique, Feature };
struct EdgeOptions {
  EdgeMode mode{EdgeMode::Feature};
  // Object-space angle between geometric face normals, in [0,180] degrees.
  // Features include angles >= this threshold; zero includes coplanar edges.
  float creaseDegrees{30};
  // Opt-in: connect exactly coincident positions across attribute seams.
  // No tolerance welding. This can also connect coincident disconnected shells;
  // call separately for meshes that must remain topologically independent.
  bool weldPositions{};
};
using Edge = std::array<uint32_t, 2>;
// Portable 16-byte record for retained GPU edge streams. No world-space
// endpoints or instance data: endpoints index the resident vertex buffer.
struct EdgeRecord {
  Edge vertices{};
  float creaseCosine{1};
  // Nonzero means always retain in Feature mode, regardless of angle.
  uint32_t forced{};
};
static_assert(sizeof(EdgeRecord) == 16);
class EdgeTopology {
public:
  std::span<const EdgeRecord> records() const { return records_; }
  uint64_t vertexCountRequired() const { return vertexCountRequired_; }
  // O(E) filtering only: no source vertex access, adjacency sort or normals.
  // Angles use the retained float cosine, matching a portable GPU comparison.
  std::vector<Edge> select(EdgeMode = EdgeMode::Feature, float creaseDegrees = 30) const;
private:
  std::vector<EdgeRecord> records_;
  uint64_t vertexCountRequired_{};
  friend EdgeTopology edgeTopology(std::span<const Vertex>, std::span<const uint32_t>, bool, uint32_t);
};
// Prepare once for a specific mesh/subset. The result owns its storage and
// retains no source spans. Welding and validation follow edges() below.
// vertexOffset relocates local endpoints into a concatenated GPU vertex array;
// local source indices are unchanged and overflow is rejected.
EdgeTopology edgeTopology(std::span<const Vertex>, std::span<const uint32_t>,
                          bool weldPositions = false, uint32_t vertexOffset = 0);
// Extract once per mesh topology/position change, not per instance movement.
// Returns unique, nonzero-length edges indexing the original vertex array,
// sorted lexicographically with ascending endpoints. Position welding chooses
// the lowest original vertex index. Vertex attributes are never changed.
// Feature mode counts identical same-winding triangles once for adjacency;
// source render geometry is untouched. It retains boundaries, genuinely
// non-manifold edges, inconsistent winding and edges incident to degenerate
// triangles conservatively. It is not a
// camera-dependent silhouette test. Nonuniform instance scale does not change
// this object-space classification.
// Invalid mode/angle, non-finite positions, incomplete triangles, out-of-range
// indices or inputs exceeding uint32 indexing throw. Inputs are never mutated.
std::vector<Edge> edges(std::span<const Vertex>, std::span<const uint32_t>,
                        EdgeOptions = {});
} // namespace ovr::geometry
