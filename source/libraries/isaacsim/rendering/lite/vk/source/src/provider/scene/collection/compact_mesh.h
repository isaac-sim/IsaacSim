// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <meshoptimizer.h>
#include <cstdint>
#include <vector>

namespace ovr::provider::collection {
struct CompactMesh {
    std::vector<float> points, normals, uv;
    std::vector<uint8_t> boundaries;
    std::vector<uint32_t> indices;
};
// Exact byte identity preserves seams, signed zero and authored invalid values.
// Triangle order and multiplicity remain unchanged, including degenerates.
inline CompactMesh compactMesh(const std::vector<float>& points,
                               const std::vector<float>& normals,
                               const std::vector<float>& uv,
                               const std::vector<uint8_t>* boundaries) {
    const size_t count = points.size() / 3;
    meshopt_Stream streams[4]{{points.data(), 12, 12}};
    size_t used = 1;
    const bool has_normals = normals.size() == points.size();
    const bool has_uv = uv.size() == count * 2;
    const bool has_boundaries = boundaries && boundaries->size() == count;
    if (has_normals) streams[used++] = {normals.data(), 12, 12};
    if (has_uv) streams[used++] = {uv.data(), 8, 8};
    if (has_boundaries) streams[used++] = {boundaries->data(), 1, 1};
    CompactMesh result;
    if (!count) return result;
    std::vector<unsigned int> remap(count);
    const size_t unique = meshopt_generateVertexRemapMulti(remap.data(), nullptr,
        count, count, streams, used);
    if (unique == count) return result;
    const auto copy = [&](auto& destination, const auto& source, size_t width) {
        destination.resize(unique * width);
        meshopt_remapVertexBuffer(destination.data(), source.data(), count,
                                 width * sizeof(source[0]), remap.data());
    };
    copy(result.points, points, 3);
    if (has_normals) copy(result.normals, normals, 3);
    if (has_uv) copy(result.uv, uv, 2);
    if (has_boundaries) copy(result.boundaries, *boundaries, 1);
    result.indices.resize(count);
    meshopt_remapIndexBuffer(result.indices.data(), nullptr, count, remap.data());
    return result;
}
} // namespace ovr::provider::collection
