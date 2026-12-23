// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/debug_lines.h>
#include <ovr/edges.h>
#include <memory>

namespace ovr {
struct MeshEdgeDraw {
  // Immutable while referenced by a renderer. Indices address the renderer's
  // uploaded vertex array. Prepare separate topology for independent subsets.
  std::shared_ptr<const geometry::EdgeTopology> topology;
  uint32_t firstInstance{}, instanceCount{1};
  // Conservative local bounds; invalid/default bounds disable frustum rejection.
  std::array<float,3> boundsMin{1,1,1}, boundsMax{-1,-1,-1};
};
struct MeshEdges {
  std::span<const MeshEdgeDraw> draws{};
  Wireframe style{};
  geometry::EdgeMode mode{geometry::EdgeMode::Feature};
  float creaseDegrees{30};
};
} // namespace ovr
