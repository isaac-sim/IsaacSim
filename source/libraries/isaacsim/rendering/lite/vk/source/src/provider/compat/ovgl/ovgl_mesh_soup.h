// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstddef>
#include <vector>

namespace ovgl::detail {

struct MeshSourceDiagnostics {
    bool has_authored_normals = false;
    bool has_authored_texcoords = false;
    bool invalid_normals = false;
    bool non_unit_normals = false;
    bool invalid_texcoords = false;
    // Texture coordinates that were not finite, written as (0, 0) (not cached: diagnostics only).
    size_t nonfinite_texcoords = 0;
};

void build_mesh_soup(
    const float* points, size_t point_count,
    const int* face_counts, size_t face_count,
    const int* face_indices, size_t face_index_count,
    const float* normals, size_t normal_count,
    const float* texcoords, size_t texcoord_count,
    const int* texcoord_indices, size_t texcoord_index_count,
    std::vector<float>& output_points,
    std::vector<float>& output_normals,
    std::vector<float>& output_texcoords,
    MeshSourceDiagnostics* diagnostics = nullptr);

}  // namespace ovgl::detail
