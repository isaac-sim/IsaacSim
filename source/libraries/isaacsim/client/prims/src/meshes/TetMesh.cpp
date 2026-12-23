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

#include "../details/GeometryWrites.hpp"
#include "MeshUtils.hpp"

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/meshes/PointBased.hpp>
#include <isaacsim/client/prims/meshes/TetMesh.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace meshes
{

namespace
{

using Triangle = std::array<int32_t, 3>;

// Counter-clockwise faces of a right-handed tetrahedron, as positions within its four vertex indices, whose normals
// point outward (see the 'tetVertexIndices' attribute of 'UsdGeomTetMesh').
constexpr std::array<Triangle, 4> g_kTetrahedronFaces{ { { 1, 2, 3 }, { 0, 3, 2 }, { 0, 1, 3 }, { 0, 2, 1 } } };

// Faces that belong to exactly one tetrahedron, given XYZW-interleaved tetrahedron indices, matching
// 'UsdGeomTetMesh::ComputeSurfaceFaces'. The faces always use the right-handed face table, whatever the prim
// orientation: a valid left-handed tetrahedron (as 'UsdGeomTetMesh::FindInvertedElements' judges it) is the mirror
// image of a right-handed one, so the left-handed orientation flips the normals of these faces back outward. The
// left-handed face table in the USD 'tetVertexIndices' documentation would point them inward, and USD does not use it
// either. The faces are sorted lexicographically for deterministic output.
std::vector<int32_t> computeSurfaceFaces(const std::vector<int32_t>& tetVertexIndices)
{
    // Each face is paired with its vertices in ascending order, since a face shared by two tetrahedra is listed with
    // opposite windings.
    const std::size_t tetrahedronCount = tetVertexIndices.size() / 4;
    std::vector<std::pair<Triangle, Triangle>> faces;
    faces.reserve(4 * tetrahedronCount);
    for (std::size_t tetrahedron = 0; tetrahedron < tetrahedronCount; ++tetrahedron)
    {
        for (const Triangle& positions : g_kTetrahedronFaces)
        {
            const Triangle face{ tetVertexIndices[4 * tetrahedron + positions[0]],
                                 tetVertexIndices[4 * tetrahedron + positions[1]],
                                 tetVertexIndices[4 * tetrahedron + positions[2]] };
            Triangle key = face;
            std::sort(key.begin(), key.end());
            faces.emplace_back(key, face);
        }
    }
    std::sort(faces.begin(), faces.end());

    // Faces with the same vertices are now adjacent: keep those that occur once.
    std::vector<Triangle> surfaceFaces;
    for (std::size_t first = 0; first < faces.size();)
    {
        std::size_t last = first + 1;
        while (last < faces.size() && faces[last].first == faces[first].first)
        {
            ++last;
        }
        if (last - first == 1)
        {
            surfaceFaces.push_back(faces[first].second);
        }
        first = last;
    }
    std::sort(surfaceFaces.begin(), surfaceFaces.end());

    std::vector<int32_t> values;
    values.reserve(3 * surfaceFaces.size());
    for (const Triangle& face : surfaceFaces)
    {
        values.insert(values.end(), face.begin(), face.end());
    }
    return values;
}

std::vector<array::Array> computeSurfaceFaceArrays(const std::vector<array::Array>& tetrahedra, std::size_t count)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.client.prims");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "TetMesh.updateSurfaceFaces");

    std::vector<array::Array> surfaceFaces;
    surfaceFaces.reserve(count);
    for (std::size_t index = 0; index < count; ++index)
    {
        const auto& vertices = details::resolveItem(tetrahedra, index, count, "tet_vertex_indices");
        surfaceFaces.emplace_back(computeSurfaceFaces(vertices.flatten().get<std::vector<int32_t>>()));
    }
    return surfaceFaces;
}

} // namespace

TetMesh::TetMesh(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : PointBased(std::move(context), paths, "TetMesh")
{
}

TetMesh TetMesh::define(const std::shared_ptr<interfaces::IContext>& context,
                        const interfaces::Paths& paths,
                        const std::optional<ColorType>& colors)
{
    TetMesh tetMeshes(context, _definePrims(context, paths, "TetMesh"));
    tetMeshes.resetXformOpProperties();
    if (colors.has_value())
    {
        tetMeshes.setDisplayColors(*colors);
    }
    return tetMeshes;
}

array::Array TetMesh::areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    return Prim(context, paths).isA("TetMesh");
}

std::vector<size_t> TetMesh::numTetrahedra() const
{
    return this->_getRaggedAttributeSizes("tetVertexIndices");
}

void TetMesh::setTetVertexIndices(const std::vector<array::Array>& tetVertexIndices,
                                  const std::optional<array::Array>& indices) const
{
    std::vector<interfaces::AttributeWrite> writes;
    _appendRaggedAttributeWrites(writes, "tetVertexIndices", tetVertexIndices, "tet_vertex_indices", 4, indices);
    if (writes.empty())
    {
        return;
    }
    const auto surfaceFaces = computeSurfaceFaceArrays(tetVertexIndices, writes.size());
    _appendRaggedAttributeWrites(
        writes, "surfaceFaceVertexIndices", surfaceFaces, "surface_face_vertex_indices", 3, indices);
    prims::details::writeGeometry(
        *m_dataInterface, writes,
        [&]
        {
            this->_setRaggedAttributeValues("tetVertexIndices", tetVertexIndices, "tet_vertex_indices", 4, indices);
            this->_setRaggedAttributeValues(
                "surfaceFaceVertexIndices", surfaceFaces, "surface_face_vertex_indices", 3, indices);
        });
}

std::vector<array::Array> TetMesh::getTetVertexIndices(const std::optional<array::Array>& indices) const
{
    return this->_getRaggedAttributeValues("tetVertexIndices", indices);
}

std::vector<array::Array> TetMesh::getSurfaceFaceVertexIndices(const std::optional<array::Array>& indices) const
{
    return this->_getRaggedAttributeValues("surfaceFaceVertexIndices", indices);
}

void TetMesh::updateSurfaceFaces(const std::optional<array::Array>& indices) const
{
    const auto tetrahedra = this->getTetVertexIndices(indices);
    const auto surfaceFaces = computeSurfaceFaceArrays(tetrahedra, tetrahedra.size());
    this->_setRaggedAttributeValues("surfaceFaceVertexIndices", surfaceFaces, "surface_face_vertex_indices", 3, indices);
}

} // namespace meshes
} // namespace prims
} // namespace client
} // namespace isaacsim
