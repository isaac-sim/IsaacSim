// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "core/content_cache.h"
#include <atomic>
#include "ovgl_mesh_soup.h"
#include "provider/point_mesh.h"
#include "provider/mesh_conversion.h"
#include "provider/scene/collection/indexed_triangle_writer.h"
#include <climits>
#include <limits>

#include <algorithm>
#include <cmath>
#include <cassert>
#include <cstdlib>
#include <cstring>
#include <stdexcept>

namespace ovgl::detail {
namespace {

template<class Output>
void push_flat_triangle(
    Output& points, Output& normals,
    const float a[3], const float b[3], const float c[3]) {
    points.insert(points.end(), a, a + 3);
    points.insert(points.end(), b, b + 3);
    points.insert(points.end(), c, c + 3);
    const float edge1[3] = { b[0]-a[0], b[1]-a[1], b[2]-a[2] };
    const float edge2[3] = { c[0]-a[0], c[1]-a[1], c[2]-a[2] };
    float normal[3] = {
        edge1[1]*edge2[2] - edge1[2]*edge2[1],
        edge1[2]*edge2[0] - edge1[0]*edge2[2],
        edge1[0]*edge2[1] - edge1[1]*edge2[0],
    };
    float length = std::sqrt(
        normal[0]*normal[0] + normal[1]*normal[1] + normal[2]*normal[2]);
    if (length < 1e-12f) length = 1.0f;
    for (float& component : normal) component /= length;
    for (int vertex = 0; vertex < 3; ++vertex)
        normals.insert(normals.end(), normal, normal + 3);
}

}  // namespace

template<class Output, bool FastNormalCheck = false>
void build_mesh_soup_impl(
    const float* points, size_t point_count,
    const int* face_counts, size_t face_count,
    const int* face_indices, size_t face_index_count,
    const float* normals, size_t normal_count,
    const float* texcoords, size_t texcoord_count,
    const int* texcoord_indices, size_t texcoord_index_count,
    Output& output_points,
    Output& output_normals,
    Output& output_texcoords,
    MeshSourceDiagnostics* diagnostics,
    bool flat_normals = false) {
    MeshSourceDiagnostics findings;
    findings.has_authored_normals = normals && normal_count > 0;
    findings.has_authored_texcoords = texcoords && texcoord_count > 0;
    const bool uv_indexed = texcoords && texcoord_indices && texcoord_index_count > 0;
    const bool uv_per_point =
        texcoords && !uv_indexed && texcoord_count == point_count && point_count > 0;
    const bool uv_per_corner =
        texcoords && !uv_indexed && texcoord_count == face_index_count &&
        face_index_count > 0;
    const bool uv_index_per_corner =
        uv_indexed && texcoord_index_count == face_index_count;
    if (findings.has_authored_texcoords &&
        !uv_per_point && !uv_per_corner && !uv_index_per_corner) {
        findings.invalid_texcoords = true;
    }

    auto lookup_uv = [&](size_t element) -> const float* {
        return element < texcoord_count ? texcoords + 2 * element : nullptr;
    };
    auto push_uv = [&](int point_index, size_t corner) {
        const float* st = nullptr;
        if (uv_indexed) {
            const size_t slot = uv_index_per_corner
                ? corner : static_cast<size_t>(std::max(point_index, 0));
            if (slot < texcoord_index_count) {
                const int element = texcoord_indices[slot];
                if (element >= 0) st = lookup_uv(static_cast<size_t>(element));
            }
        } else if (uv_per_corner && corner < texcoord_count) {
            st = texcoords + 2 * corner;
        } else if (uv_per_point && point_index >= 0) {
            st = lookup_uv(static_cast<size_t>(point_index));
        }
        if (!st && findings.has_authored_texcoords)
            findings.invalid_texcoords = true;
        // A non-finite coordinate (assets carry a few: the SimReady forklifts' 188 of 656k) samples
        // texel (0, 0) and leaves the rest of the mesh valid; an invalid mesh would untexture every
        // UDIM set it binds.
        float u = st ? st[0] : 0.0f, v = st ? st[1] : 0.0f;
        if (!std::isfinite(u) || !std::isfinite(v)) {
            u = v = 0.0f;
            ++findings.nonfinite_texcoords;
        }
        output_texcoords.push_back(u);
        output_texcoords.push_back(v);
    };
    auto point = [&](int index, float output[3]) {
        if (index < 0 || static_cast<size_t>(index) >= point_count) {
            output[0] = output[1] = output[2] = 0.0f;
            return;
        }
        output[0] = points[3 * index + 0];
        output[1] = points[3 * index + 1];
        output[2] = points[3 * index + 2];
    };

    /* USD normals may be vertex/varying (#points) or faceVarying
     * (#faceVertices). Preserve either authored stream while expanding the
     * polygon fan. Apple's meshes use indexed face-varying UVs and
     * face-varying normals; discarding the latter produces visible faceting. */
    const bool normals_per_corner =
        normals && normal_count == face_index_count && face_index_count > 0;
    const bool normals_per_point =
        normals && normal_count == point_count && point_count > 0;
    const bool authored_normals = normals_per_corner || normals_per_point;
    if (findings.has_authored_normals && !authored_normals)
        findings.invalid_normals = true;
    auto normal = [&](int point_index, size_t corner, float output[3]) {
        const float* source = nullptr;
        if (normals_per_corner && corner < normal_count)
            source = normals + 3 * corner;
        else if (normals_per_point && point_index >= 0 &&
                 static_cast<size_t>(point_index) < normal_count)
            source = normals + 3 * static_cast<size_t>(point_index);
        if (!source) {
            output[0] = output[1] = 0.0f;
            output[2] = 1.0f;
            return;
        }
        output[0] = source[0];
        output[1] = source[1];
        output[2] = source[2];
        const float squared_length =
            source[0] * source[0] + source[1] * source[1] +
            source[2] * source[2];
        // This interior interval is strictly inside the original 1% length
        // tolerance. Leave all boundary and invalid cases on the original path.
        // Finite positive sums of squares also prove all components finite.
        if constexpr (FastNormalCheck) {
            if (squared_length >= 0.981f && squared_length <= 1.019f)
                return;
        }
        if (!std::isfinite(source[0]) || !std::isfinite(source[1]) ||
            !std::isfinite(source[2]) || !std::isfinite(squared_length) ||
            squared_length <= 1e-20f) {
            findings.invalid_normals = true;
        } else if (std::fabs(std::sqrt(squared_length) - 1.0f) > 0.01f) {
            /* Validate the authored vertex/corner stream, not the interpolated
             * fragment normal: interpolation makes even valid unit endpoints
             * non-unit before the shader's required normalization. */
            findings.non_unit_normals = true;
        }
    };

    /* No authored normals: SMOOTH-shade rather than facet.
     *
     * Official ovrtx 0.4 smooth-shades a polygonal mesh that authors no
     * normals; ovgl faceted it, which on dense tessellation reads as a blocky,
     * quantised surface. Measured on a 48x96 sphere probe under the g1_view
     * rig: with normals authored both stacks render a clean highlight, with
     * them absent official was unchanged and ovgl broke into visible ~4 px
     * facets. Nothing in the G1 hits this (all 98 of its meshes author
     * faceVarying normals, which the branch above already honours) -- it is
     * every OTHER unnormaled asset that was faceted.
     *
     * Area-weighted vertex normals, the standard construction: accumulate each
     * face's UNNORMALISED Newell normal into its corners and normalise once at
     * the end. Newell rather than a single edge cross product because it is
     * correct for non-planar n-gons, and its magnitude is twice the polygon
     * area -- so the area weighting falls out for free, with no per-face sqrt.
     * O(faceIndices + points), one sqrt per point. */
    std::vector<float> computed_normals;
    if (!authored_normals && !flat_normals && point_count > 0 && face_count > 0) {
        computed_normals.assign(point_count * 3, 0.0f);
        size_t scan = 0;
        for (size_t face = 0; face < face_count; ++face) {
            const int count = face_counts[face];
            if (count < 3) {
                if (count > 0) scan += static_cast<size_t>(count);
                continue;
            }
            if (scan + static_cast<size_t>(count) > face_index_count) break;
            float face_normal[3] = { 0.0f, 0.0f, 0.0f };
            for (int k = 0; k < count; ++k) {
                float current[3], next[3];
                point(face_indices[scan + static_cast<size_t>(k)], current);
                point(face_indices[scan + static_cast<size_t>((k + 1) % count)], next);
                face_normal[0] += (current[1] - next[1]) * (current[2] + next[2]);
                face_normal[1] += (current[2] - next[2]) * (current[0] + next[0]);
                face_normal[2] += (current[0] - next[0]) * (current[1] + next[1]);
            }
            for (int k = 0; k < count; ++k) {
                const int index = face_indices[scan + static_cast<size_t>(k)];
                if (index < 0 || static_cast<size_t>(index) >= point_count) continue;
                computed_normals[3 * static_cast<size_t>(index) + 0] += face_normal[0];
                computed_normals[3 * static_cast<size_t>(index) + 1] += face_normal[1];
                computed_normals[3 * static_cast<size_t>(index) + 2] += face_normal[2];
            }
            scan += static_cast<size_t>(count);
        }
        for (size_t vertex = 0; vertex < point_count; ++vertex) {
            float* n = &computed_normals[3 * vertex];
            const float length = std::sqrt(n[0]*n[0] + n[1]*n[1] + n[2]*n[2]);
            /* An isolated or fully degenerate vertex contributes no area; +Z
             * matches the fallback the authored-normal path already uses. */
            if (length < 1e-12f) { n[0] = n[1] = 0.0f; n[2] = 1.0f; }
            else { n[0] /= length; n[1] /= length; n[2] /= length; }
        }
    }
    auto push_computed_normal = [&](int point_index) {
        if (point_index >= 0 && static_cast<size_t>(point_index) < point_count) {
            const float* n = &computed_normals[3 * static_cast<size_t>(point_index)];
            output_normals.insert(output_normals.end(), n, n + 3);
        } else {
            output_normals.push_back(0.0f);
            output_normals.push_back(0.0f);
            output_normals.push_back(1.0f);
        }
    };

    size_t corner = 0;
    for (size_t face = 0; face < face_count; ++face) {
        const int count = face_counts[face];
        if (count < 3) {
            // Stock HdMeshUtil skips degenerate faces but still walks past
            // their corners (pxr/imaging/hd/meshUtil.cpp, ComputeTriangleIndices).
            if (count > 0) corner += static_cast<size_t>(count);
            continue;
        }
        if (corner + static_cast<size_t>(count) > face_index_count)
            break;
        const int first_index = face_indices[corner];
        float first[3];
        point(first_index, first);
        for (int offset = 1; offset < count - 1; ++offset) {
            const int second_index = face_indices[corner + offset];
            const int third_index = face_indices[corner + offset + 1];
            if constexpr (requires { output_points.beginTriangle(offset); })
                output_points.beginTriangle(offset);
            if constexpr (requires { output_points.indexedTriangle(
                    first_index, second_index, third_index, corner, offset, point, normal); }) {
                output_points.indexedTriangle(first_index, second_index, third_index,
                                              corner, offset, point, normal);
                continue;
            }
            float second[3], third[3];
            point(second_index, second);
            point(third_index, third);
            if (authored_normals) {
                float first_normal[3], second_normal[3], third_normal[3];
                normal(first_index, corner, first_normal);
                normal(second_index, corner + static_cast<size_t>(offset), second_normal);
                normal(third_index, corner + static_cast<size_t>(offset) + 1, third_normal);
                output_points.insert(output_points.end(), first, first + 3);
                output_points.insert(output_points.end(), second, second + 3);
                output_points.insert(output_points.end(), third, third + 3);
                output_normals.insert(output_normals.end(), first_normal, first_normal + 3);
                output_normals.insert(output_normals.end(), second_normal, second_normal + 3);
                output_normals.insert(output_normals.end(), third_normal, third_normal + 3);
            } else if (!computed_normals.empty()) {
                output_points.insert(output_points.end(), first, first + 3);
                output_points.insert(output_points.end(), second, second + 3);
                output_points.insert(output_points.end(), third, third + 3);
                push_computed_normal(first_index);
                push_computed_normal(second_index);
                push_computed_normal(third_index);
            } else {
                push_flat_triangle(
                    output_points, output_normals, first, second, third);
            }
            push_uv(first_index, corner);
            push_uv(second_index, corner + static_cast<size_t>(offset));
            push_uv(third_index, corner + static_cast<size_t>(offset) + 1);
            if constexpr (requires { output_points.finishTriangle(); })
                output_points.finishTriangle();
        }
        corner += static_cast<size_t>(count);
    }
    if (diagnostics) *diagnostics = findings;
}


namespace {
struct SoupOutput {
    float* cursor;
    float* end() const { return cursor; }
    void insert(float*, const float* first, const float* last) {
        const size_t count = static_cast<size_t>(last - first);
        std::memcpy(cursor, first, count * sizeof(float));
        cursor += count;
    }
    void push_back(float value) { *cursor++ = value; }
};
}
void build_mesh_soup_configured(
    const float* points, size_t point_count,
    const int* face_counts, size_t face_count,
    const int* face_indices, size_t face_index_count,
    const float* normals, size_t normal_count,
    const float* texcoords, size_t texcoord_count,
    const int* texcoord_indices, size_t texcoord_index_count,
    std::vector<float>& output_points,
    std::vector<float>& output_normals,
    std::vector<float>& output_texcoords,
    MeshSourceDiagnostics* diagnostics, const ovr::provider::MeshConversionSettings& settings) {

    if (!settings.direct_soup) {
        build_mesh_soup_impl(points, point_count, face_counts, face_count,
            face_indices, face_index_count, normals, normal_count,
            texcoords, texcoord_count, texcoord_indices, texcoord_index_count,
            output_points, output_normals, output_texcoords, diagnostics, settings.flat_normals);
        return;
    }
    size_t corners = 0, triangles = 0;
    const size_t limit = (output_points.max_size() - output_points.size()) / 9;
    for (size_t face = 0; face < face_count; ++face) {
        const int count = face_counts[face];
        if (count <= 0) continue;
        const size_t n = static_cast<size_t>(count);
        if (corners > face_index_count || n > face_index_count - corners) break;
        corners += n;
        if (n < 3) continue;
        if (n - 2 > limit - triangles)
            throw std::length_error("Triangle expansion exceeds vector capacity");
        triangles += n - 2;
    }
    if (triangles > (output_normals.max_size() - output_normals.size()) / 9 ||
        triangles > (output_texcoords.max_size() - output_texcoords.size()) / 6)
        throw std::length_error("Triangle attributes exceed vector capacity");
    const size_t p = output_points.size(), n = output_normals.size(),
                 uv = output_texcoords.size();
    output_points.resize(p + triangles * 9);
    output_normals.resize(n + triangles * 9);
    output_texcoords.resize(uv + triangles * 6);
    // Do not perform arithmetic on null data() for an empty output.
    SoupOutput po{triangles ? output_points.data() + p : nullptr};
    SoupOutput no{triangles ? output_normals.data() + n : nullptr};
    SoupOutput uvo{triangles ? output_texcoords.data() + uv : nullptr};
    if (settings.fast_normal_check)
        build_mesh_soup_impl<SoupOutput, true>(points, point_count, face_counts, face_count,
            face_indices, face_index_count, normals, normal_count,
            texcoords, texcoord_count, texcoord_indices, texcoord_index_count,
            po, no, uvo, diagnostics, settings.flat_normals);
    else
        build_mesh_soup_impl<SoupOutput, false>(points, point_count, face_counts, face_count,
            face_indices, face_index_count, normals, normal_count,
            texcoords, texcoord_count, texcoord_indices, texcoord_index_count,
            po, no, uvo, diagnostics, settings.flat_normals);
    assert(!triangles || po.cursor == output_points.data() + output_points.size());
    assert(!triangles || no.cursor == output_normals.data() + output_normals.size());
    assert(!triangles || uvo.cursor == output_texcoords.data() + output_texcoords.size());
}

namespace {
struct PointMeshOutput {
    std::vector<float>& positions;
    std::vector<float>& normals;
    std::vector<float>& texcoords;
    std::vector<uint32_t>& heads;
    uint32_t* cursor;
    size_t pointCount;

    template<class Point, class Normal>
    void indexedTriangle(int a, int b, int c, size_t corner, int offset,
                         const Point& point, const Normal& normal) {
        const int source[] = {a, b, c};
        const size_t corners[] = {corner, corner + size_t(offset), corner + size_t(offset) + 1};
        for (size_t v = 0; v < 3; ++v) {
            const int index = source[v];
            const size_t slot = index >= 0 && size_t(index) < pointCount
                ? size_t(index) : pointCount;
            uint32_t& id = heads[slot];
            if (!id) {
                float p[3], n[3];
                point(index, p);
                normal(index, corners[v], n);
                positions.insert(positions.end(), p, p + 3);
                normals.insert(normals.end(), n, n + 3);
                texcoords.push_back(0.0f);
                texcoords.push_back(0.0f);
                id = uint32_t(positions.size() / 3);
            }
            *cursor++ = id - 1;
        }
    }
    // The shared template also contains ordinary soup writes. Eligibility and
    // the triangle hook above must handle every emitted triangle for this sink.
    float* end() const { return nullptr; }
    void insert(float*, const float*, const float*) {
        throw std::logic_error("Unexpected point mesh attribute layout");
    }
    void push_back(float) {
        throw std::logic_error("Unexpected point mesh attribute layout");
    }
};
}

bool try_build_point_mesh_configured(
    const float* points, size_t point_count,
    const int* face_counts, size_t face_count,
    const int* face_indices, size_t face_index_count,
    const float* normals, size_t normal_count,
    const float* texcoords, size_t texcoord_count,
    const int* texcoord_indices, size_t texcoord_index_count,
    std::vector<float>& output_points, std::vector<float>& output_normals,
    std::vector<float>& output_texcoords, std::vector<uint32_t>& output_indices,
    MeshSourceDiagnostics* diagnostics, const ovr::provider::MeshConversionSettings& settings) {
    // Corner normals take precedence in the original helper when counts match
    // both layouts. Exclude that ambiguity, UV seams, and non-fresh outputs.
    if (!settings.point_indexed || !points || !normals ||
        !point_count || normal_count != point_count || normal_count == face_index_count ||
        (texcoords && texcoord_count) || point_count >= size_t(INT_MAX) ||
        !output_points.empty() || !output_normals.empty() ||
        !output_texcoords.empty() || !output_indices.empty()) return false;
    size_t corners = 0, triangles = 0;
    for (size_t face = 0; face < face_count; ++face) {
        const int count = face_counts[face];
        if (count <= 0) continue;
        const size_t n = size_t(count);
        if (corners > face_index_count || n > face_index_count - corners) break;
        corners += n;
        if (n < 3) continue;
        if (n - 2 > size_t(INT_MAX) / 3 - triangles) return false;
        triangles += n - 2;
    }
    const size_t capacity = std::min(point_count + 1, triangles * 3);
    output_points.reserve(capacity * 3);
    output_normals.reserve(capacity * 3);
    output_texcoords.reserve(capacity * 2);
    output_indices.resize(triangles * 3);
    std::vector<uint32_t> heads(triangles ? point_count + 1 : 0);
    PointMeshOutput out{output_points, output_normals, output_texcoords, heads,
                        output_indices.data(), point_count};
    if (settings.fast_normal_check)
        build_mesh_soup_impl<PointMeshOutput, true>(points, point_count, face_counts, face_count,
            face_indices, face_index_count, normals, normal_count, texcoords, texcoord_count,
            texcoord_indices, texcoord_index_count, out, out, out, diagnostics, settings.flat_normals);
    else
        build_mesh_soup_impl<PointMeshOutput, false>(points, point_count, face_counts, face_count,
            face_indices, face_index_count, normals, normal_count, texcoords, texcoord_count,
            texcoord_indices, texcoord_index_count, out, out, out, diagnostics, settings.flat_normals);
    assert(!triangles || out.cursor == output_indices.data() + output_indices.size());
    return true;
}


namespace {
struct IndexedOutput {
    ovr::provider::collection::IndexedTriangleWriter& writer;
    float* base;
    float* cursor;
    IndexedOutput* normalOutput{};
    IndexedOutput* uvOutput{};
    bool continueFan{};
    void beginTriangle(int offset) { continueFan = offset > 1; }
    float* end() const { return cursor; }
    void insert(float*, const float* begin, const float* end) {
        std::memcpy(cursor,begin,size_t(end-begin)*sizeof(float));
        cursor+=end-begin;
    }
    void push_back(float value) { *cursor++=value; }
    void finishTriangle() {
        writer.finish(continueFan); cursor=base;
        normalOutput->cursor=normalOutput->base;
        uvOutput->cursor=uvOutput->base;
    }
};
}
bool try_build_indexed_mesh_configured(
    const float* points, size_t point_count,
    const int* face_counts, size_t face_count,
    const int* face_indices, size_t face_index_count,
    const float* normals, size_t normal_count,
    const float* texcoords, size_t texcoord_count,
    const int* texcoord_indices, size_t texcoord_index_count,
    std::vector<float>& output_points, std::vector<float>& output_normals,
    std::vector<float>& output_texcoords, std::vector<uint32_t>& output_indices,
    MeshSourceDiagnostics* diagnostics, const ovr::provider::MeshConversionSettings& settings) {
    if (!settings.general_indexed ||
        !output_points.empty() || !output_normals.empty() ||
        !output_texcoords.empty() || !output_indices.empty()) return false;
    ovr::provider::collection::IndexedTriangleWriter writer(
        output_points,output_normals,output_texcoords,output_indices);
    IndexedOutput po{writer,writer.points.data(),writer.points.data()};
    IndexedOutput no{writer,writer.normals.data(),writer.normals.data()};
    IndexedOutput uvo{writer,writer.uv.data(),writer.uv.data()};
    po.normalOutput=&no; po.uvOutput=&uvo;
    if (settings.fast_normal_check)
        build_mesh_soup_impl<IndexedOutput,true>(points,point_count,face_counts,face_count,
            face_indices,face_index_count,normals,normal_count,texcoords,texcoord_count,
            texcoord_indices,texcoord_index_count,po,no,uvo,diagnostics, settings.flat_normals);
    else
        build_mesh_soup_impl<IndexedOutput,false>(points,point_count,face_counts,face_count,
            face_indices,face_index_count,normals,normal_count,texcoords,texcoord_count,
            texcoord_indices,texcoord_index_count,po,no,uvo,diagnostics, settings.flat_normals);
    return true;
}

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
    MeshSourceDiagnostics* diagnostics) {
    build_mesh_soup_configured(points, point_count, face_counts, face_count, face_indices, face_index_count,
        normals, normal_count, texcoords, texcoord_count, texcoord_indices, texcoord_index_count,
        output_points, output_normals, output_texcoords, diagnostics,
        ovr::provider::mesh_conversion_settings());
}

bool try_build_point_mesh(
    const float* points, size_t point_count,
    const int* face_counts, size_t face_count,
    const int* face_indices, size_t face_index_count,
    const float* normals, size_t normal_count,
    const float* texcoords, size_t texcoord_count,
    const int* texcoord_indices, size_t texcoord_index_count,
    std::vector<float>& output_points, std::vector<float>& output_normals,
    std::vector<float>& output_texcoords, std::vector<uint32_t>& output_indices,
    MeshSourceDiagnostics* diagnostics) {
    return try_build_point_mesh_configured(points, point_count, face_counts, face_count, face_indices, face_index_count,
        normals, normal_count, texcoords, texcoord_count, texcoord_indices, texcoord_index_count,
        output_points, output_normals, output_texcoords, output_indices, diagnostics,
        ovr::provider::mesh_conversion_settings());
}

bool try_build_indexed_mesh(
    const float* points, size_t point_count,
    const int* face_counts, size_t face_count,
    const int* face_indices, size_t face_index_count,
    const float* normals, size_t normal_count,
    const float* texcoords, size_t texcoord_count,
    const int* texcoord_indices, size_t texcoord_index_count,
    std::vector<float>& output_points, std::vector<float>& output_normals,
    std::vector<float>& output_texcoords, std::vector<uint32_t>& output_indices,
    MeshSourceDiagnostics* diagnostics) {
    return try_build_indexed_mesh_configured(points, point_count, face_counts, face_count, face_indices, face_index_count,
        normals, normal_count, texcoords, texcoord_count, texcoord_indices, texcoord_index_count,
        output_points, output_normals, output_texcoords, output_indices, diagnostics,
        ovr::provider::mesh_conversion_settings());
}

}  // namespace ovgl::detail

namespace ovr::provider {
MeshConversionSize mesh_conversion_size(const MeshConversionInput& input) {
    MeshConversionSize result;
    size_t corners = 0;
    constexpr size_t maximum_triangle_bytes = 3 * (8 * sizeof(float) + sizeof(uint32_t));
    constexpr size_t maximum_triangles = std::numeric_limits<size_t>::max() / maximum_triangle_bytes;
    for (const int count : input.face_counts) {
        if (count <= 0) continue;
        const size_t size = static_cast<size_t>(count);
        if (size > input.face_indices.size() - corners) break;
        corners += size;
        if (size < 3) continue;
        if (size - 2 > maximum_triangles - result.triangles)
            throw std::length_error("Mesh conversion output size overflow");
        result.triangles += size - 2;
    }
    result.maximum_output_bytes = result.triangles * maximum_triangle_bytes;
    return result;
}
MeshConversionSettings mesh_conversion_settings() {
    const auto enabled = [](const char* name) {
        const char* value = std::getenv(name);
        return !value || std::strcmp(value, "0") != 0;
    };
    return {enabled("OVR_POINT_MESH"), enabled("OVR_INDEXED_MESH"),
            enabled("OVR_SOUP_DIRECT"), enabled("OVR_FAST_NORMAL_CHECK")};
}
namespace {
MeshConversionResult convert_mesh_uncached(const MeshConversionInput& input, const MeshConversionSettings& settings);
// Persistent cache for large conversions (Phase 4). convert_mesh is a pure
// function of its arrays and settings; DSX's oversized meshes convert inline
// for about 3 s. Only inputs with at least OVR_MESH_CACHE_MIN_INDICES face
// indices (1M) are cached, bounding disk use to the meshes that dominate.
// Opt-in (OVR_MESH_CACHE=1): on DSX a warm relaunch saves about 2 s of mesh
// assembly, but a cold launch writes 640 MB synchronously (+3 s).
// OVR_MESH_CACHE_DIR and OVR_MESH_CACHE_BYTES (2 GiB) control storage.
struct MeshCache {
    std::filesystem::path directory;
    uint64_t budget{}, minimum{};
    std::atomic<uint64_t> stored{};
};
MeshCache* mesh_cache() {
    static MeshCache* cache = []() -> MeshCache* {
        const char* enabled = std::getenv("OVR_MESH_CACHE");
        if (!enabled || std::strcmp(enabled, "1") != 0) return nullptr;
        auto directory = ovr::content::userDirectory("OVR_MESH_CACHE_DIR", "meshes");
        if (directory.empty()) return nullptr;
        try {
            auto* cache = new MeshCache; // Leaked: workers may outlive statics.
            cache->directory = std::move(directory);
            cache->budget = 2ull << 30;
            if (const char* value = std::getenv("OVR_MESH_CACHE_BYTES"))
                cache->budget = std::strtoull(value, nullptr, 10);
            cache->minimum = 1000000;
            if (const char* value = std::getenv("OVR_MESH_CACHE_MIN_INDICES"))
                cache->minimum = std::strtoull(value, nullptr, 10);
            ovr::content::prune(cache->directory, cache->budget);
            return cache;
        } catch (...) {
            return nullptr;
        }
    }();
    return cache;
}
constexpr uint64_t mesh_cache_version = 2;
constexpr char mesh_cache_magic[8] = {'O', 'V', 'R', 'M', 'E', 'S', 'H', '1'};
template <class T> void hash_span(ovr::content::Hasher& h, std::span<const T> values) {
    h.word(values.size());
    h.bytes(values.data(), values.size_bytes());
}
template <class T> void put_vector(std::vector<uint8_t>& out, const std::vector<T>& values) {
    const uint64_t count = values.size();
    const auto* c = reinterpret_cast<const uint8_t*>(&count);
    out.insert(out.end(), c, c + 8);
    const auto* p = reinterpret_cast<const uint8_t*>(values.data());
    out.insert(out.end(), p, p + values.size() * sizeof(T));
}
template <class T> bool get_vector(std::span<const uint8_t>& in, std::vector<T>& values) {
    uint64_t count;
    if (in.size() < 8) return false;
    std::memcpy(&count, in.data(), 8);
    in = in.subspan(8);
    if (count > in.size() / sizeof(T)) return false;
    values.resize(count);
    std::memcpy(values.data(), in.data(), count * sizeof(T));
    in = in.subspan(count * sizeof(T));
    return true;
}
} // namespace

MeshConversionResult convert_mesh(const MeshConversionInput& input, const MeshConversionSettings& settings) {
    auto* cache = mesh_cache();
    if (!cache || input.face_indices.size() < cache->minimum)
        return convert_mesh_uncached(input, settings);
    ovr::content::Hasher h;
    h.word(mesh_cache_version);
    h.word(ovr::content::buildIdentity());
    h.word((uint64_t(input.flat_normals) << 5) | (uint64_t(input.preserve_corners) << 4) | (uint64_t(settings.point_indexed) << 3) |
           (uint64_t(settings.general_indexed) << 2) | (uint64_t(settings.direct_soup) << 1) |
           uint64_t(settings.fast_normal_check));
    hash_span(h, input.points);
    hash_span(h, input.normals);
    hash_span(h, input.texcoords);
    hash_span(h, input.face_counts);
    hash_span(h, input.face_indices);
    hash_span(h, input.texcoord_indices);
    const auto key = h.finish();
    const auto path = ovr::content::entryPath(cache->directory, key, ".mesh");
    std::vector<uint8_t> file;
    if (ovr::content::readFile(path, file, uint64_t(1) << 34) && file.size() >= 40 &&
        std::memcmp(file.data(), mesh_cache_magic, 8) == 0) {
        uint64_t a, b, sum;
        std::memcpy(&a, file.data() + 8, 8);
        std::memcpy(&b, file.data() + 16, 8);
        std::memcpy(&sum, file.data() + 24, 8);
        std::span<const uint8_t> payload(file.data() + 32, file.size() - 32);
        MeshConversionResult cached;
        uint8_t flags[5];
        if (a == key[0] && b == key[1] && ovr::content::checksum(payload) == sum &&
            payload.size() >= 5) {
            std::memcpy(flags, payload.data(), 5);
            auto in = payload.subspan(5);
            if (get_vector(in, cached.points) && get_vector(in, cached.normals) &&
                get_vector(in, cached.texcoords) && get_vector(in, cached.indices) && in.empty()) {
                cached.diagnostics = {bool(flags[0]), bool(flags[1]), bool(flags[2]),
                                      bool(flags[3]), bool(flags[4])};
                const size_t vertices = cached.points.size() / 3;
                bool valid = cached.points.size() % 3 == 0 &&
                    (cached.normals.empty() || cached.normals.size() == cached.points.size()) &&
                    (cached.texcoords.empty() || cached.texcoords.size() / 2 == vertices) &&
                    cached.indices.size() % 3 == 0;
                for (const auto index : cached.indices) valid = valid && index < vertices;
                if (valid) return cached;
            }
        }
    }
    auto output = convert_mesh_uncached(input, settings);
    try {
        std::vector<uint8_t> payload;
        const auto& d = output.diagnostics;
        const uint8_t flags[5]{d.has_authored_normals, d.has_authored_texcoords, d.invalid_normals,
                               d.non_unit_normals, d.invalid_texcoords};
        payload.insert(payload.end(), flags, flags + 5);
        put_vector(payload, output.points);
        put_vector(payload, output.normals);
        put_vector(payload, output.texcoords);
        put_vector(payload, output.indices);
        std::vector<uint8_t> out(mesh_cache_magic, mesh_cache_magic + 8);
        const uint64_t header[3]{key[0], key[1], ovr::content::checksum(payload)};
        const auto* hp = reinterpret_cast<const uint8_t*>(header);
        out.insert(out.end(), hp, hp + sizeof(header));
        out.insert(out.end(), payload.begin(), payload.end());
        if (cache->stored.fetch_add(out.size()) + out.size() <= cache->budget)
            ovr::content::writeAtomic(path, out);
    } catch (...) {
    }
    return output;
}
namespace {
MeshConversionResult convert_mesh_uncached(const MeshConversionInput& input, const MeshConversionSettings& shared) {
    MeshConversionResult output;
    MeshConversionSettings settings = shared;
    settings.flat_normals = input.flat_normals;
    const auto compact = [&](auto build) {
        return build(input.points.data(), input.points.size() / 3,
            input.face_counts.data(), input.face_counts.size(),
            input.face_indices.data(), input.face_indices.size(),
            input.normals.empty() ? nullptr : input.normals.data(), input.normals.size() / 3,
            input.texcoords.empty() ? nullptr : input.texcoords.data(), input.texcoords.size() / 2,
            input.texcoord_indices.empty() ? nullptr : input.texcoord_indices.data(), input.texcoord_indices.size(),
            output.points, output.normals, output.texcoords, output.indices, &output.diagnostics, settings);
    };
    if (!input.preserve_corners && (compact(ovgl::detail::try_build_point_mesh_configured) ||
                                   compact(ovgl::detail::try_build_indexed_mesh_configured))) return output;
    ovgl::detail::build_mesh_soup_configured(input.points.data(), input.points.size() / 3,
        input.face_counts.data(), input.face_counts.size(),
        input.face_indices.data(), input.face_indices.size(),
        input.normals.empty() ? nullptr : input.normals.data(), input.normals.size() / 3,
        input.texcoords.empty() ? nullptr : input.texcoords.data(), input.texcoords.size() / 2,
        input.texcoord_indices.empty() ? nullptr : input.texcoord_indices.data(), input.texcoord_indices.size(),
        output.points, output.normals, output.texcoords, &output.diagnostics, settings);
    return output;
}
} // namespace
} // namespace ovr::provider
