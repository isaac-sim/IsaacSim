// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/debug_lines.h>
#include <ovr/mesh_edges.h>
#include <vector>
#include <cstdint>
struct ovgl_renderer;
extern "C" void ovr_replace_debug_lines(ovgl_renderer*, std::vector<ovr::DebugLine>&&);
extern "C" uint32_t ovr_debug_line_count(const ovgl_renderer*);
extern "C" void ovr_set_wireframe(ovgl_renderer*, const ovr::Wireframe&);
extern "C" ovr::Wireframe ovr_get_wireframe(const ovgl_renderer*);
struct OvrMeshEdgeSettings {
  ovr::Wireframe style{};
  ovr::geometry::EdgeMode mode{ovr::geometry::EdgeMode::Feature};
  float creaseDegrees{30};
  bool weldPositions{true};
};
extern "C" void ovr_set_mesh_edges(ovgl_renderer*, const OvrMeshEdgeSettings&);
extern "C" OvrMeshEdgeSettings ovr_get_mesh_edges(const ovgl_renderer*);
