// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <span>
#include <string>
#include <unordered_map>
#include <vector>

namespace ovr::scene {

/* Portable UsdSkel evaluator for OVStage scene collection.
 *
 * The renderer has no OpenUSD dependency. OVPopulation mirrors the
 * authored UsdSkel arrays and relationships into ovstage, and this class
 * consumes only those portable columns. The implementation follows OpenUSD's
 * row-vector linear-blend convention and NanoUSD's OpenGL reference path.
 */
class UsdSkelDeformer {
public:
    using AttributeReader = std::function<bool(
        const std::string& prim_path,
        const std::string& attribute_name,
        std::vector<uint8_t>& output)>;

    // One instance per immutable collection snapshot/ordinal. Recreate after
    // authored changes; inherited targets and skeleton poses are retained.
    explicit UsdSkelDeformer(AttributeReader reader);

    /* Deform points and authored normals in mesh-local space. Normals may be
     * vertex-rate (#points) or face-varying (#faceVertexIndices). Returns true
     * only when a complete inherited UsdSkel binding was evaluated. */
    bool deform(const std::string& mesh_path,
                const int* face_vertex_indices,
                size_t face_vertex_index_count,
                std::vector<float>& points,
                std::vector<float>& normals);

    // Fresh outputs only. The source bytes are borrowed for this call. A false
    // result leaves outputs empty; a true result owns the deformed float arrays.
    bool deform_from_bytes(const std::string& mesh_path,
                           const int* face_vertex_indices, size_t face_vertex_index_count,
                           std::span<const uint8_t> source_points,
                           std::span<const uint8_t> source_normals,
                           std::vector<float>& points, std::vector<float>& normals);

private:
    bool deform_impl(const std::string& mesh_path,
                     const int* face_vertex_indices, size_t face_vertex_index_count,
                     std::vector<float>& points, std::vector<float>& normals,
                     const std::span<const uint8_t>* source_points,
                     const std::span<const uint8_t>* source_normals);
    struct SkeletonPose;

    bool read_attribute(const std::string& path, const std::string& name,
                        std::vector<uint8_t>& output) const;
    bool read_inherited_attribute(const std::string& path, const std::string& name,
                                  std::vector<uint8_t>& output) const;
    std::string read_inherited_target(const std::string& path,
                                      const std::string& relationship);
    const SkeletonPose* pose_for(const std::string& skeleton_path);

    AttributeReader reader_;
    std::unordered_map<std::string, std::unordered_map<std::string, std::string>> target_cache_;
    std::unordered_map<std::string, std::shared_ptr<SkeletonPose>> pose_cache_;
};

} // namespace ovr::scene
