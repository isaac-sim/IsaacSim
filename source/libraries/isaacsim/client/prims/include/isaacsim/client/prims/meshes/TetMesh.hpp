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

#pragma once

#include <isaacsim/client/prims/meshes/PointBased.hpp>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace meshes
{

/**
 * @class TetMesh
 * @brief Wrapper over one or more USD TetMesh (tetrahedral volume mesh) prims.
 * @details
 * The constructor wraps existing USD TetMesh prims, while @c define creates new, empty ones and wraps them.
 * Points, normals, display colors and extents are inherited from PointBased; this class adds the tetrahedra
 * and the triangle surface faces derived from them.
 *
 * TetMesh attributes are ragged: each prim holds its own number of points and tetrahedra. Accessors therefore
 * take and return one array per selected prim rather than a single batched array. All methods that accept an
 * @p indices parameter operate only on the prims at those positions; when @p indices is omitted, all wrapped
 * prims are processed. Where a method takes a list of arrays, a single-element list is broadcast to every
 * selected prim.
 */
class ISAACSIM_CLIENT_PRIMS_API TetMesh : public PointBased
{
public:
    /**
     * @brief Construct a TetMesh wrapper over existing prims.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths Single path or list of paths to existing USD TetMesh prims.
     *                  May include regular expressions.
     * @throws std::runtime_error if a path does not correspond to an existing USD TetMesh prim.
     */
    TetMesh(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths);
    ~TetMesh() override = default;

    /**
     * @brief Define new, empty USD TetMesh prims and wrap them.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths   Single path or list of paths to non-existing prims.
     * @param[in] colors  Initial display colors, as accepted by @c setDisplayColors. Optional.
     * @return Wrapper over the defined prims.
     * @throws std::runtime_error if a path corresponds to an existing prim or is invalid.
     * @throws std::invalid_argument if a color token is not recognized, in which case the prims are already
     *         defined.
     */
    static TetMesh define(const std::shared_ptr<interfaces::IContext>& context,
                          const interfaces::Paths& paths,
                          const std::optional<ColorType>& colors = std::nullopt);

    /**
     * @brief Check whether the prims at the given paths are of the type handled by this class.
     * @details The paths are resolved against the context before being checked.
     *          Since this method is static, the returned array is always allocated on the CPU.
     * @param[in] context Simulation context the prims are checked in.
     * @param[in] paths Single path string or list of path strings. May include regular
     *                  expressions that are expanded against the context.
     * @return Boolean flags (dtype bool, shape @c (N,1)), one per resolved prim.
     * @throws std::runtime_error if the given paths do not correspond to existing prims.
     */
    static array::Array areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths);

    /**
     * @brief Get the number of tetrahedra of all wrapped prims.
     * @return Tetrahedron counts, as given by the size of each prim's @c tetVertexIndices array, one per wrapped
     *         prim.
     */
    std::vector<size_t> numTetrahedra() const;

    /**
     * @brief Set the tetrahedra of the selected prims and update their surface faces.
     * @details Each tetrahedron lists four indices into the prim's points. With the default @c rightHanded
     *          orientation, its counter-clockwise faces are @c [1,2,3], @c [0,3,2], @c [0,1,3] and @c [0,2,1],
     *          whose normals point outward. Setting the prim orientation to match the vertex order is the
     *          caller's responsibility.
     * @param[in] tetVertexIndices List (shape @c (N,)) of tetrahedron arrays (shape @c (number of tetrahedra, 4)).
     *                             Broadcast rules apply.
     * @param[in] indices          Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if @p tetVertexIndices holds neither one array nor one per selected prim.
     * @throws interfaces::StatusError if the context refuses the edit (see the class notes).
     */
    void setTetVertexIndices(const std::vector<array::Array>& tetVertexIndices,
                             const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the tetrahedra of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return List (shape @c (N,)) of tetrahedron arrays (shape @c (number of tetrahedra, 4)).
     */
    std::vector<array::Array> getTetVertexIndices(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the triangle surface faces of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return List (shape @c (N,)) of triangle arrays (shape @c (number of surface faces, 3)).
     */
    std::vector<array::Array> getSurfaceFaceVertexIndices(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Recompute the triangle surface faces of the selected prims from their current tetrahedra.
     * @details The surface faces are the tetrahedron faces that belong to a single tetrahedron. They keep the
     *          winding their tetrahedron gives them, whatever the prim orientation: a valid @c leftHanded
     *          tetrahedron mirrors a @c rightHanded one, and the orientation flips the face normals so that they
     *          still point outward. Faces are sorted lexicographically, so the result matches
     *          @c UsdGeomTetMesh::ComputeSurfaceFaces. Use this method after authoring tetrahedra outside
     *          @c setTetVertexIndices.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void updateSurfaceFaces(const std::optional<array::Array>& indices = std::nullopt) const;
};

} // namespace meshes
} // namespace prims
} // namespace client
} // namespace isaacsim
