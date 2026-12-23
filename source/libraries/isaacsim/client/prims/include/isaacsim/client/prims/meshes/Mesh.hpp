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
 * @class Mesh
 * @brief Wrapper over one or more USD Mesh (points connected into edges and faces) prims.
 * @details
 * The constructor wraps existing USD Mesh prims, while @c define creates new ones (optionally generating
 * primitive geometry) and wraps them. Points, normals, display colors and extents are inherited from
 * PointBased.
 *
 * Mesh attributes are ragged: each prim holds its own number of points, faces, creases and corners.
 * Accessors therefore take and return one array per selected prim rather than a single batched array.
 * All methods that accept an @p indices parameter operate only on the prims at those positions; when
 * @p indices is omitted, all wrapped prims are processed. Where a method takes a list of arrays, a
 * single-element list is broadcast to every selected prim.
 */
class ISAACSIM_CLIENT_PRIMS_API Mesh : public PointBased
{
public:
    /**
     * @brief Construct a Mesh wrapper over existing prims.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths Single path or list of paths to existing USD Mesh prims.
     *                  May include regular expressions.
     * @throws std::runtime_error if a path does not correspond to an existing USD Mesh prim.
     */
    Mesh(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths);
    ~Mesh() override = default;

    /**
     * @brief Define new USD Mesh prims, optionally generate their geometry, and wrap them.
     * @details
     * @p primitives selects the geometry generated at each path. Supported names are @c "Cone", @c "Cube",
     * @c "Cylinder", @c "Disk", @c "Plane", @c "Sphere" and @c "Torus"; a single name is broadcast to every
     * path. The generated primitives are Z-up and are sized to a half extent of 50 cm expressed in stage
     * units. If @p primitives is omitted, empty meshes are created instead.
     *
     * @param[in] context    Simulation context retained by the wrapper.
     * @param[in] paths      Single path or list of paths to non-existing prims.
     * @param[in] primitives Names of the primitives to generate (shape @c (N,)). Optional.
     * @param[in] colors     Initial display colors. Optional.
     * @return Wrapper over the defined prims.
     * @throws std::runtime_error if a path corresponds to an existing prim or is invalid.
     * @throws std::invalid_argument if a primitive name is not supported, or if the number of primitives
     *         is neither one nor the number of paths. Nothing is defined. A color token that is not recognized
     *         also throws, after the prims are defined.
     */
    static Mesh define(const std::shared_ptr<interfaces::IContext>& context,
                       const interfaces::Paths& paths,
                       const std::optional<std::variant<std::string, std::vector<std::string>>>& primitives = std::nullopt,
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
     * @brief Get the number of faces of all wrapped meshes.
     * @return Face counts, as given by the size of each prim's @c faceVertexCounts array, one per wrapped prim.
     */
    std::vector<size_t> numFaces() const;

    /**
     * @brief Set the face (3D model flat surface) specifications of the selected prims.
     * @param[in] vertexIndices               List (shape @c (N,)) of point indices for each vertex of each face
     *                                        (shape @c (sum of all elements of the vertexCounts,)). Optional.
     * @param[in] vertexCounts                List (shape @c (N,)) of the number of vertices in each face, which is
     *                                        also the number of consecutive entries in @c faceVertexIndices that
     *                                        define the face (shape @c (number of faces,)). Optional.
     * @param[in] varyingLinearInterpolations Face-varying interpolation rules in the interior of face-varying
     *                                        regions and at the boundaries for subdivision surfaces
     *                                        (shape @c (N,)). Optional.
     * @param[in] holeIndices                 List (shape @c (N,)) of indices of all faces to treat as holes, that
     *                                        is, made invisible (shape @c (up to the number of faces,)). Optional.
     * @param[in] indices                     Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if none of @p vertexIndices, @p vertexCounts,
     *         @p varyingLinearInterpolations and @p holeIndices is defined.
     */
    void setFaceSpecifications(
        const std::optional<std::vector<array::Array>>& vertexIndices = std::nullopt,
        const std::optional<std::vector<array::Array>>& vertexCounts = std::nullopt,
        const std::optional<std::variant<std::string, std::vector<std::string>>>& varyingLinearInterpolations = std::nullopt,
        const std::optional<std::vector<array::Array>>& holeIndices = std::nullopt,
        const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the face (3D model flat surface) specifications of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Four-element tuple. 1) List of point indices for each vertex of each face.
     *         2) List of the number of vertices in each face. 3) List of face-varying interpolation rules.
     *         4) List of indices of all face holes.
     */
    std::tuple<std::vector<array::Array>, std::vector<array::Array>, std::vector<std::string>, std::vector<array::Array>> getFaceSpecifications(
        const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the crease (set of adjacent sharpened edges) specifications of the selected prims.
     * @param[in] creaseIndices     List (shape @c (N,)) of point indices grouped into sets of successive pairs
     *                              that identify the edges to crease
     *                              (shape @c (sum of all elements of the creaseLengths,)). Broadcast rules apply.
     * @param[in] creaseLengths     List (shape @c (N,)) of the number of points of each crease, whose indices are
     *                              successively laid out in @c creaseIndices (shape @c (number of creases,)).
     *                              Since each crease is at least one edge long, every element is at least two.
     *                              Broadcast rules apply.
     * @param[in] creaseSharpnesses List (shape @c (N,)) of per-crease or per-edge sharpness values
     *                              (shape @c (number of creases,) or
     *                              @c (sum over all X of (creaseLengths[X] - 1),)). Broadcast rules apply.
     * @param[in] indices           Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if the sum of the elements of @p creaseLengths is not equal to the number of
     *         elements of @p creaseIndices, or if the number of elements of @p creaseSharpnesses matches neither
     *         the number of elements of @p creaseLengths nor the sum over all X of @c (creaseLengths[X] - 1), or if a
     *         list holds neither one array nor one per selected prim. Nothing is authored.
     */
    void setCreaseSpecifications(const std::vector<array::Array>& creaseIndices,
                                 const std::vector<array::Array>& creaseLengths,
                                 const std::vector<array::Array>& creaseSharpnesses,
                                 const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the crease (set of adjacent sharpened edges) specifications of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Three-element tuple. 1) List of point indices. 2) List of the number of points of each crease.
     *         3) List of sharpness values.
     */
    std::tuple<std::vector<array::Array>, std::vector<array::Array>, std::vector<array::Array>> getCreaseSpecifications(
        const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the corner specifications of the selected prims.
     * @param[in] cornerIndices     List (shape @c (N,)) of point indices (shape @c (number of target points,))
     *                              for which a corresponding sharpness value is given in @p cornerSharpnesses.
     *                              Broadcast rules apply.
     * @param[in] cornerSharpnesses List (shape @c (N,)) of sharpness values (shape @c (number of target points,))
     *                              associated with the points given in @p cornerIndices. Broadcast rules apply.
     * @param[in] indices           Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if a pair of items from @p cornerIndices and @p cornerSharpnesses has
     *         different sizes, or if a list holds neither one array nor one per selected prim. Nothing is authored.
     */
    void setCornerSpecifications(const std::vector<array::Array>& cornerIndices,
                                 const std::vector<array::Array>& cornerSharpnesses,
                                 const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the corner specifications of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Two-element tuple. 1) List of point indices. 2) List of sharpness values.
     */
    std::tuple<std::vector<array::Array>, std::vector<array::Array>> getCornerSpecifications(
        const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the subdivision specifications of the selected prims.
     * @param[in] subdivisionSchemes        Subdivision schemes (shape @c (N,)). Optional.
     * @param[in] interpolateBoundaries     Boundary interpolation rules for faces adjacent to boundary edges
     *                                      and points (shape @c (N,)). Optional.
     * @param[in] triangleSubdivisionRules  Subdivision rules for the *Catmull-Clark* scheme, used to reduce
     *                                      artifacts when subdividing triangles (shape @c (N,)). Optional.
     * @param[in] indices                   Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if none of @p subdivisionSchemes, @p interpolateBoundaries and
     *         @p triangleSubdivisionRules is defined.
     */
    void setSubdivisionSpecifications(
        const std::optional<std::variant<std::string, std::vector<std::string>>>& subdivisionSchemes = std::nullopt,
        const std::optional<std::variant<std::string, std::vector<std::string>>>& interpolateBoundaries = std::nullopt,
        const std::optional<std::variant<std::string, std::vector<std::string>>>& triangleSubdivisionRules = std::nullopt,
        const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the subdivision specifications of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Three-element tuple. 1) Subdivision schemes. 2) Boundary interpolation rules.
     *         3) Triangle subdivision rules.
     */
    std::tuple<std::vector<std::string>, std::vector<std::string>, std::vector<std::string>> getSubdivisionSpecifications(
        const std::optional<array::Array>& indices = std::nullopt) const;
};

} // namespace meshes
} // namespace prims
} // namespace client
} // namespace isaacsim
