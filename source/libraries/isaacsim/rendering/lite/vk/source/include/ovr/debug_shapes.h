// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/debug_lines.h>
#include <vector>

namespace ovr::debug {
using Point = std::array<float, 3>;
struct Style {
  std::array<float, 4> color{1, 1, 1, 1};
  float width{1}, depthBias{};
  bool depthTest{true};
};
// Append world-space segments to a reusable batch for FrameRequest::debugLines.
// Invalid/non-finite inputs or unrepresentable endpoints throw without changing
// the batch. Width is (0,256], color and depthBias are [0,1].
// Half axes include scale/orientation; non-orthogonal and mirrored axes are
// valid. Collapsed box dimensions are allowed (zero-length lines remain
// invisible).
void box(std::vector<DebugLine> &, Point center,
         const std::array<Point, 3> &halfAxes, const Style & = {});
// Three orthogonal great circles. Radius must be positive. Curve segments must
// be a multiple of four in [4,256]; this is visualization, not collision
// geometry.
void sphere(std::vector<DebugLine> &, Point center, float radius,
            unsigned segments = 32, const Style & = {});
// Endpoints are hemisphere centers, not the outermost tips. Two meridian
// outlines and end rings; coincident endpoints reduce to a sphere.
void capsule(std::vector<DebugLine> &, Point a, Point b, float radius,
             unsigned segments = 32, const Style & = {});
// Shaft and four-sided wire arrowhead for forces, velocities and contacts.
// Nonzero shaft; positive world-space head radius/length, length <= shaft
// length.
void arrow(std::vector<DebugLine> &, Point start, Point tip, float headLength,
           float headRadius, const Style & = {});
} // namespace ovr::debug
