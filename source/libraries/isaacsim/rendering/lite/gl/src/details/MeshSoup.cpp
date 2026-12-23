// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "MeshSoup.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace isaacsim
{
namespace rendering
{
namespace lite
{
namespace gl
{
namespace details
{
namespace
{

void pushFlatTriangle(
    std::vector<float>& points, std::vector<float>& normals, const float a[3], const float b[3], const float c[3])
{
    points.insert(points.end(), a, a + 3);
    points.insert(points.end(), b, b + 3);
    points.insert(points.end(), c, c + 3);
    const float edge1[3] = { b[0] - a[0], b[1] - a[1], b[2] - a[2] };
    const float edge2[3] = { c[0] - a[0], c[1] - a[1], c[2] - a[2] };
    float normal[3] = {
        edge1[1] * edge2[2] - edge1[2] * edge2[1],
        edge1[2] * edge2[0] - edge1[0] * edge2[2],
        edge1[0] * edge2[1] - edge1[1] * edge2[0],
    };
    float length = std::sqrt(normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]);
    if (length < 1e-12f)
    {
        length = 1.0f;
    }
    for (float& component : normal)
    {
        component /= length;
    }
    for (int vertex = 0; vertex < 3; ++vertex)
    {
        normals.insert(normals.end(), normal, normal + 3);
    }
}

} // namespace

void buildMeshSoup(const float* points,
                   size_t pointCount,
                   const int* faceCounts,
                   size_t faceCount,
                   const int* faceIndices,
                   size_t faceIndexCount,
                   const float* normals,
                   size_t normalCount,
                   const float* texcoords,
                   size_t texcoordCount,
                   const int* texcoordIndices,
                   size_t texcoordIndexCount,
                   std::vector<float>& outputPoints,
                   std::vector<float>& outputNormals,
                   std::vector<float>& outputTexcoords)
{
    const bool uvIndexed = texcoords && texcoordIndices && texcoordIndexCount > 0;
    const bool uvPerPoint = texcoords && !uvIndexed && texcoordCount == pointCount && pointCount > 0;
    const bool uvPerCorner = texcoords && !uvIndexed && texcoordCount == faceIndexCount && faceIndexCount > 0;
    const bool uvIndexPerCorner = uvIndexed && texcoordIndexCount == faceIndexCount;

    auto lookupUv = [&](size_t element) -> const float*
    { return element < texcoordCount ? texcoords + 2 * element : nullptr; };
    auto pushUv = [&](int pointIndex, size_t corner)
    {
        const float* st = nullptr;
        if (uvIndexed)
        {
            const size_t slot = uvIndexPerCorner ? corner : static_cast<size_t>(std::max(pointIndex, 0));
            if (slot < texcoordIndexCount)
            {
                const int element = texcoordIndices[slot];
                if (element >= 0)
                {
                    st = lookupUv(static_cast<size_t>(element));
                }
            }
        }
        else if (uvPerCorner && corner < texcoordCount)
        {
            st = texcoords + 2 * corner;
        }
        else if (uvPerPoint && pointIndex >= 0)
        {
            st = lookupUv(static_cast<size_t>(pointIndex));
        }
        outputTexcoords.push_back(st ? st[0] : 0.0f);
        outputTexcoords.push_back(st ? st[1] : 0.0f);
    };
    auto point = [&](int index, float output[3])
    {
        if (index < 0 || static_cast<size_t>(index) >= pointCount)
        {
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
    const bool normalsPerCorner = normals && normalCount == faceIndexCount && faceIndexCount > 0;
    const bool normalsPerPoint = normals && normalCount == pointCount && pointCount > 0;
    const bool authoredNormals = normalsPerCorner || normalsPerPoint;
    auto normal = [&](int pointIndex, size_t corner, float output[3])
    {
        const float* source = nullptr;
        if (normalsPerCorner && corner < normalCount)
        {
            source = normals + 3 * corner;
        }
        else if (normalsPerPoint && pointIndex >= 0 && static_cast<size_t>(pointIndex) < normalCount)
        {
            source = normals + 3 * static_cast<size_t>(pointIndex);
        }
        if (!source)
        {
            output[0] = output[1] = 0.0f;
            output[2] = 1.0f;
            return;
        }
        output[0] = source[0];
        output[1] = source[1];
        output[2] = source[2];
    };

    /* No authored normals: SMOOTH-shade rather than facet.
     *
     * Official ovrtx 0.4 smooth-shades a polygonal mesh that authors no
     * normals; lite.gl faceted it, which on dense tessellation reads as a blocky,
     * quantised surface. Measured on a 48x96 sphere probe under the g1_view
     * rig: with normals authored both stacks render a clean highlight, with
     * them absent official was unchanged and lite.gl broke into visible ~4 px
     * facets. Nothing in the G1 hits this (all 98 of its meshes author
     * faceVarying normals, which the branch above already honours) -- it is
     * every OTHER unnormaled asset that was faceted.
     *
     * Area-weighted vertex normals, the standard construction: accumulate each
     * face's UNNORMALISED Newell normal into its corners and normalize once at
     * the end. Newell rather than a single edge cross product because it is
     * correct for non-planar n-gons, and its magnitude is twice the polygon
     * area -- so the area weighting falls out for free, with no per-face sqrt.
     * O(faceIndices + points), one sqrt per point. */
    std::vector<float> computedNormals;
    if (!authoredNormals && pointCount > 0 && faceCount > 0)
    {
        computedNormals.assign(pointCount * 3, 0.0f);
        size_t scan = 0;
        for (size_t face = 0; face < faceCount; ++face)
        {
            const int count = faceCounts[face];
            if (count < 3)
            {
                if (count > 0)
                {
                    scan += static_cast<size_t>(count);
                }
                continue;
            }
            if (scan + static_cast<size_t>(count) > faceIndexCount)
            {
                break;
            }
            float faceNormal[3] = { 0.0f, 0.0f, 0.0f };
            for (int k = 0; k < count; ++k)
            {
                float current[3], next[3];
                point(faceIndices[scan + static_cast<size_t>(k)], current);
                point(faceIndices[scan + static_cast<size_t>((k + 1) % count)], next);
                faceNormal[0] += (current[1] - next[1]) * (current[2] + next[2]);
                faceNormal[1] += (current[2] - next[2]) * (current[0] + next[0]);
                faceNormal[2] += (current[0] - next[0]) * (current[1] + next[1]);
            }
            for (int k = 0; k < count; ++k)
            {
                const int index = faceIndices[scan + static_cast<size_t>(k)];
                if (index < 0 || static_cast<size_t>(index) >= pointCount)
                {
                    continue;
                }
                computedNormals[3 * static_cast<size_t>(index) + 0] += faceNormal[0];
                computedNormals[3 * static_cast<size_t>(index) + 1] += faceNormal[1];
                computedNormals[3 * static_cast<size_t>(index) + 2] += faceNormal[2];
            }
            scan += static_cast<size_t>(count);
        }
        for (size_t vertex = 0; vertex < pointCount; ++vertex)
        {
            float* n = &computedNormals[3 * vertex];
            const float length = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
            /* An isolated or fully degenerate vertex contributes no area; +Z
             * matches the fallback the authored-normal path already uses. */
            if (length < 1e-12f)
            {
                n[0] = n[1] = 0.0f;
                n[2] = 1.0f;
            }
            else
            {
                n[0] /= length;
                n[1] /= length;
                n[2] /= length;
            }
        }
    }
    auto pushComputedNormal = [&](int pointIndex)
    {
        if (pointIndex >= 0 && static_cast<size_t>(pointIndex) < pointCount)
        {
            const float* n = &computedNormals[3 * static_cast<size_t>(pointIndex)];
            outputNormals.insert(outputNormals.end(), n, n + 3);
        }
        else
        {
            outputNormals.push_back(0.0f);
            outputNormals.push_back(0.0f);
            outputNormals.push_back(1.0f);
        }
    };

    size_t corner = 0;
    for (size_t face = 0; face < faceCount; ++face)
    {
        const int count = faceCounts[face];
        if (count < 3)
        {
            // Stock HdMeshUtil skips degenerate faces but still walks past
            // their corners (pxr/imaging/hd/meshUtil.cpp, ComputeTriangleIndices).
            if (count > 0)
            {
                corner += static_cast<size_t>(count);
            }
            continue;
        }
        if (corner + static_cast<size_t>(count) > faceIndexCount)
        {
            break;
        }
        const int firstIndex = faceIndices[corner];
        float first[3];
        point(firstIndex, first);
        for (int offset = 1; offset < count - 1; ++offset)
        {
            const int secondIndex = faceIndices[corner + offset];
            const int thirdIndex = faceIndices[corner + offset + 1];
            float second[3], third[3];
            point(secondIndex, second);
            point(thirdIndex, third);
            if (authoredNormals)
            {
                float firstNormal[3], secondNormal[3], thirdNormal[3];
                normal(firstIndex, corner, firstNormal);
                normal(secondIndex, corner + static_cast<size_t>(offset), secondNormal);
                normal(thirdIndex, corner + static_cast<size_t>(offset) + 1, thirdNormal);
                outputPoints.insert(outputPoints.end(), first, first + 3);
                outputPoints.insert(outputPoints.end(), second, second + 3);
                outputPoints.insert(outputPoints.end(), third, third + 3);
                outputNormals.insert(outputNormals.end(), firstNormal, firstNormal + 3);
                outputNormals.insert(outputNormals.end(), secondNormal, secondNormal + 3);
                outputNormals.insert(outputNormals.end(), thirdNormal, thirdNormal + 3);
            }
            else if (!computedNormals.empty())
            {
                outputPoints.insert(outputPoints.end(), first, first + 3);
                outputPoints.insert(outputPoints.end(), second, second + 3);
                outputPoints.insert(outputPoints.end(), third, third + 3);
                pushComputedNormal(firstIndex);
                pushComputedNormal(secondIndex);
                pushComputedNormal(thirdIndex);
            }
            else
            {
                pushFlatTriangle(outputPoints, outputNormals, first, second, third);
            }
            pushUv(firstIndex, corner);
            pushUv(secondIndex, corner + static_cast<size_t>(offset));
            pushUv(thirdIndex, corner + static_cast<size_t>(offset) + 1);
        }
        corner += static_cast<size_t>(count);
    }
}

} // namespace details
} // namespace gl
} // namespace lite
} // namespace rendering
} // namespace isaacsim
