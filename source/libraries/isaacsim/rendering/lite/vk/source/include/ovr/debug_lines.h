// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
namespace ovr {
// World-space debug segment, independent of scene materials and lighting.
// Width is in output pixels, in (0,256]. Lines have butt caps and no joins.
// Zero-length segments are invisible. Color is display-referred straight-alpha
// RGBA. Depth testing reads opaque/cutout scene depth; lines never write depth.
// Overlapping lines blend in input order, including depth-tested lines.
struct DebugLine {
  std::array<float, 3> start{}, end{};
  std::array<float, 4> color{1, 1, 1, 1};
  float width{1};
  // Nonnegative device-depth offset toward the camera, for coplanar edges.
  float depthBias{};
  bool depthTest{true};
};
// Triangle-topology overlay; includes tessellation diagonals and both sides.
// Material opacity does not erase topology. Shared triangle edges may overlap;
// antialiased fringes blend repeatedly even for opaque colors. Use MeshEdges
// with unique topology for uniform shared-edge coverage. Not a feature-edge extractor.
struct Wireframe {
  bool enabled{};
  bool depthTest{true};
  float width{1};
  // Device-depth bias defaults to zero: a fixed positive offset can expose
  // hidden edges at large camera distances. Applications may opt in explicitly.
  float depthBias{};
  std::array<float, 4> color{0, 0, 0, 1};
};
} // namespace ovr
