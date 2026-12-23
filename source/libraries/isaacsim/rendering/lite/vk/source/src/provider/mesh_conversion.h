// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "ovgl_mesh_soup.h"
#include <span>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace ovr::provider {
// Borrowed immutable CPU arrays, after attribute selection and deformation.
// No SDK leases or scene context escape into conversion. The caller retains all
// input storage until the synchronous conversion finishes.
struct MeshConversionInput {
    std::span<const float> points, normals, texcoords;
    std::span<const int> face_counts, face_indices, texcoord_indices;
    bool preserve_corners = false; // Subset partitioning needs the expanded fan.
    // No authored normals and subdivisionScheme "none": shade each face flat,
    // as RTX does (luxtest iesTest's cube matched RTX within 1% once flat).
    // Subdivision meshes keep area-weighted smooth normals.
    bool flat_normals = false;
};
struct MeshConversionSettings {
    bool point_indexed = true;
    bool general_indexed = true;
    bool direct_soup = true;
    bool fast_normal_check = true;
    bool flat_normals = false; // Per input (MeshConversionInput::flat_normals).
};
// Capture on the collection thread, before launching any conversion jobs.
MeshConversionSettings mesh_conversion_settings();
struct MeshConversionResult {
    std::vector<float> points, normals, texcoords;
    std::vector<uint32_t> indices;
    ovgl::detail::MeshSourceDiagnostics diagnostics;
};
struct MeshConversionSize {
    size_t triangles = 0;
    size_t maximum_output_bytes = 0;
};
// Counts the same complete polygon fans as conversion, without dereferencing
// vertex/index payloads. Bounds logical output bytes only: allocator capacity,
// indexed-writer scratch and retained inputs need separate scheduling budgets.
MeshConversionSize mesh_conversion_size(const MeshConversionInput& input);
// Owns every output. Does not publish meshes, resolve materials, or access stage
// state or environment settings. Settings and input lifetimes are explicit.
MeshConversionResult convert_mesh(const MeshConversionInput& input, const MeshConversionSettings& settings);
} // namespace ovr::provider
