// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovr/scene.h>
#include <optional>
#include <stop_token>
#include <vector>

namespace ovr::geometry {
struct LodOptions {
  // Targets may be unreachable because of seams, borders or the error limit.
  float triangleRatio{0.5f};
  float relativeError{0.001f};
  // Keep open boundaries fixed so independently prepared draw ranges do not
  // open cracks. Disabling this requires an independently validated boundary.
  bool lockBorders{true};
  // When attribute-aware simplification cannot reach twice the target, fall
  // back to topology-free clustering within the same error bound. Output still
  // addresses original vertices; the reported error governs selection.
  bool sloppyFallback{false};
  // Levels > 1 prepare a chain whose triangle ratios fall geometrically to
  // triangleRatio, each simplified from the original (at most 7).
  uint32_t levels{1};
};
struct Lod {
  // Local indices into the ORIGINAL input vertices. No vertex bytes change;
  // different levels can share the existing vertex allocation.
  std::vector<uint32_t> indices;
  // Combined geometric/attribute error estimate, scaled to object-space mesh
  // extent. This is NOT a strict displacement bound or a foliage coverage test.
  float error{};
  // Chain levels, finest first, addressing ranges of `indices`. Each error is
  // that level's own error against the source. Empty for a single level,
  // which then spans all of `indices` with `error`.
  struct Level { uint32_t first{}, count{}; float error{}; };
  std::vector<Level> levels;
};
// Prepare one material/draw range from already interpreted triangle vertices.
// Identical vertex records are welded internally; UV/color/normal seams remain.
// Never pass triangles from different materials or with unsupported per-face
// data. Source geometry must remain available for picking, debug and fallback.
// nullopt means cancellation or no reduction; callers retain the source range.
// Malformed/non-finite input or invalid options throw invalid_argument.
// Owns all scratch/output; independent calls are safe on worker threads. Input
// spans must remain alive/immutable until return. Cancellation is checked between
// preparation phases; the upstream simplifier itself is not interruptible.
std::optional<Lod> prepareLod(std::span<const Vertex>, std::span<const uint32_t>,
                            LodOptions = {}, std::stop_token = {});
} // namespace ovr::geometry
