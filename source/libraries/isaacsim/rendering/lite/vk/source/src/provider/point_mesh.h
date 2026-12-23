// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "ovgl_mesh_soup.h"
#include <cstddef>
#include <cstdint>
#include <vector>

namespace ovgl::detail {
// Fresh outputs only. Returns false without modifying outputs when the source
// layout cannot reuse point attributes exactly, or the comparison switch is off.
// Implemented alongside the shared triangulator to reuse its face walk and
// normal diagnostics. Vertices retain their first occurrence order.
bool try_build_point_mesh(
    const float* points, size_t point_count,
    const int* face_counts, size_t face_count,
    const int* face_indices, size_t face_index_count,
    const float* normals, size_t normal_count,
    const float* texcoords, size_t texcoord_count,
    const int* texcoord_indices, size_t texcoord_index_count,
    std::vector<float>& output_points, std::vector<float>& output_normals,
    std::vector<float>& output_texcoords, std::vector<uint32_t>& output_indices,
    MeshSourceDiagnostics* diagnostics);
// General exact streaming writer, including authored UV seams and generated normals.
bool try_build_indexed_mesh(
    const float* points, size_t point_count,
    const int* face_counts, size_t face_count,
    const int* face_indices, size_t face_index_count,
    const float* normals, size_t normal_count,
    const float* texcoords, size_t texcoord_count,
    const int* texcoord_indices, size_t texcoord_index_count,
    std::vector<float>& output_points, std::vector<float>& output_normals,
    std::vector<float>& output_texcoords, std::vector<uint32_t>& output_indices,
    MeshSourceDiagnostics* diagnostics);
} // namespace ovgl::detail
