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

#include <isaacsim/client/prims/Xform.hpp>
#include <isaacsim/common/interfaces/IData.hpp>

#include <cstddef>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace meshes
{

/**
 * @class PointBased
 * @brief Base class for wrappers over USD point-based geometry prims (@c Mesh, @c Points, @c TetMesh).
 * @details
 * Extends Xform with access to the attributes that every @c UsdGeomPointBased prim holds: points, normals,
 * display colors and extents.
 *
 * Geometry setters derive the extent (the surface faces for a TetMesh's tetrahedra) from the requested values and use
 * the other dimensions as read: during a run, a dimension written earlier in the same step is not seen yet. They submit
 * the edit and its derived value together; where the context cannot take them together, they write the edit, then the
 * derived value. During a run, a second dependent setter on one prim before a step is refused whole with
 * WRITE_CONFLICT. Exception: called from inside the caller's own participant activation, or through a UsdContext
 * attached to a running stage, its edit can be stored while its bounds are refused. The WRITE_CONFLICT refusal holds
 * only when both setters land in the same step: while another thread steps the simulation, a step can complete between
 * them, and the second setter's bounds then use the other dimensions from before the first setter. Pause, or write the
 * dimensions with the extent through a view. During a run, host code takes one value per selected prim; a single value
 * for several prims is refused. A remote client sends the edit and its bounds as one request, within the host's
 * request-size limit; split larger selections. The bounds follow the requested values; a stronger layer opinion on, or
 * a non-schema stored type of, the edited attribute is not supported.
 *
 * Point-based attributes are ragged: each prim holds its own number of points. Accessors therefore take and
 * return one array per selected prim rather than a single batched array. All methods that accept an
 * @p indices parameter operate only on the prims at those positions; when @p indices is omitted, all wrapped
 * prims are processed. Where a method takes a list of arrays, a single-element list is broadcast to every
 * selected prim.
 */
class ISAACSIM_CLIENT_PRIMS_API PointBased : public Xform
{
public:
    ~PointBased() override = default;

    /** @brief Abstract base: define prims through a concrete subclass (e.g. @c Mesh::define) instead. */
    static void define(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths) = delete;

    /**
     * @brief Check whether the prims at the given paths are of the type handled by this class.
     * @details As the base class of all point-based geometry, this method tests for the @c UsdGeomPointBased
     *          schema. Since @c PointBased is also the base of types without a wrapper (e.g. @c BasisCurves),
     *          a @c true flag does not imply the prim can be wrapped by a concrete subclass; use the
     *          subclass-specific @c areOfType for that.
     *
     *          The paths are resolved against the context before being checked.
     *          Since this method is static, the returned array is always allocated on the CPU.
     * @param[in] context Simulation context the prims are checked in.
     * @param[in] paths Single path string or list of path strings. May include regular
     *                  expressions that are expanded against the context.
     * @return Boolean flags (dtype bool, shape @c (N,1)), one per resolved prim.
     * @throws std::runtime_error if the given paths do not correspond to existing prims.
     */
    static array::Array areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths);

    /**
     * @brief Get the number of points of all wrapped prims.
     * @return Point counts, as given by the size of each prim's @c points array, one per wrapped prim.
     */
    std::vector<size_t> numPoints() const;

    /**
     * @brief Set the points (in local space) of the selected prims and write their extents derived from the new
     *        points.
     * @param[in] points  List (shape @c (N,)) of point arrays (shape @c (number of points, 3)).
     *                    Broadcast rules apply.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if @p points holds neither one array nor one per selected prim.
     * @throws interfaces::StatusError if the context refuses the edit (see the class notes).
     */
    void setPoints(const std::vector<array::Array>& points,
                   const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the points (in local space) of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return List (shape @c (N,)) of point arrays (shape @c (number of points, 3)).
     */
    std::vector<array::Array> getPoints(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the normals (object-space orientation for individual points) of the selected prims.
     * @note Normals should not be authored on a subdivided USD Mesh, since the subdivision algorithm
     *       defines its own normals.
     * @param[in] normals List (shape @c (N,)) of normal arrays (shape @c (number of normals, 3)).
     *                    Broadcast rules apply.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if @p normals holds neither one array nor one per selected prim.
     */
    void setNormals(const std::vector<array::Array>& normals,
                    const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the normals (object-space orientation for individual points) of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return List (shape @c (N,)) of normal arrays (shape @c (number of normals, 3)).
     */
    std::vector<array::Array> getNormals(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the display colors (@c primvars:displayColor) of the selected prims.
     * @details A single color is authored per prim, and the interpolation of the primvar is set to @c constant
     *          where the context supports property metadata. An empty selection writes nothing.
     * @param[in] colors  Normalized RGB display colors (shape @c (N,3)), a single color token, or a list of
     *                    them (shape @c (N,)). Supported tokens include hex codes and X11/CSS4 color names
     *                    without spaces, as well as any other format supported by Matplotlib; the alpha
     *                    channel is ignored. Numeric values follow broadcast rules, so a flat input describes
     *                    a single color shared by every prim: an RGB triple, or a single component spread over
     *                    the three channels.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if a color token is not recognized, or if the colors cannot be broadcast to
     *         the number of selected prims.
     */
    void setDisplayColors(const ColorType& colors, const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Update the USD extent attribute of the selected prims to match their current geometry.
     * @details The base implementation bounds the points. Use this method after authoring the geometry
     *          outside the point-based setters.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    virtual void updateExtents(const std::optional<array::Array>& indices = std::nullopt) const;

protected:
    /**
     * @brief Construct a PointBased wrapper over existing prims.
     * @param[in] context  Simulation context retained by the wrapper.
     * @param[in] paths    Single path or list of paths to existing USD point-based prims.
     * @param[in] typeName USD geometry type name every wrapped prim must be.
     * @throws std::runtime_error if a path does not correspond to an existing prim of type @p typeName.
     */
    PointBased(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths, const std::string& typeName);

    /**
     * @brief Calls a function with a single-prim wrapper over each selected prim, in selection order.
     * @details Ragged attributes are read and written one prim at a time; the wrapper lets the function access
     *          several attributes of a prim through one selection.
     * @param[in] indices  Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] function Callable taking the wrapper (@c const Prim&) and the selection row (@c size_t).
     * @throws std::out_of_range if an index is out of range.
     */
    template <class Function>
    void _forEachSelectedPrim(const std::optional<array::Array>& indices, Function&& function) const
    {
        const std::vector<int64_t> indexValues = _resolveIndexValues(indices);
        for (size_t row = 0; row < indexValues.size(); ++row)
        {
            const Prim prim(m_context, m_paths[static_cast<size_t>(indexValues[row])], /*resolvePaths=*/false);
            function(prim, row);
        }
    }

    /**
     * @brief Compute the local bounds of the selected prims from the supplied points.
     * @details @c setPoints uses it to derive the bounds it writes.
     * @param[in] points List of XYZ point arrays, one per selected prim or one shared by every selected prim.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Minimum and maximum XYZ coordinates per prim with shape @c (N,2,3).
     */
    virtual array::Array _computeExtents(const std::vector<array::Array>& points,
                                         const std::optional<array::Array>& indices) const;

    /**
     * @brief Author a ragged array attribute, one array per selected prim.
     * @param[in] attributeName  Name of the array attribute to author.
     * @param[in] values         List of arrays, one per selected prim, or a single array for every selected prim.
     * @param[in] argumentName   Name of the caller's argument, reported in error messages.
     * @param[in] componentCount Number of components per element (e.g. 3 for @c point3f[]), or 1 for scalars.
     * @param[in] indices        Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if @p values holds neither one array nor one per selected prim. Nothing is
     *         authored.
     */
    void _setRaggedAttributeValues(const std::string& attributeName,
                                   const std::vector<array::Array>& values,
                                   const char* argumentName,
                                   int64_t componentCount,
                                   const std::optional<array::Array>& indices) const;

    /**
     * @brief Append one write per selected prim for a ragged array attribute.
     * @param[in,out] writes Destination batch.
     * @param[in] attributeName Name of the array attribute.
     * @param[in] values List of arrays, one per selected prim or one shared by every selected prim.
     * @param[in] argumentName Name of the caller's argument for error messages.
     * @param[in] componentCount Number of components per element, or one for scalars.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument If values cannot be assigned to the selection or reshaped.
     */
    void _appendRaggedAttributeWrites(std::vector<interfaces::AttributeWrite>& writes,
                                      const std::string& attributeName,
                                      const std::vector<array::Array>& values,
                                      const char* argumentName,
                                      int64_t componentCount,
                                      const std::optional<array::Array>& indices) const;

    /**
     * @brief Read a ragged array attribute, one array per selected prim.
     * @param[in] attributeName Name of the array attribute to read.
     * @param[in] indices       Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] allowMissing  Return an empty array for a prim without this attribute.
     * @return List (shape @c (N,)) of the attribute arrays.
     */
    std::vector<array::Array> _getRaggedAttributeValues(const std::string& attributeName,
                                                        const std::optional<array::Array>& indices,
                                                        bool allowMissing = false) const;

    /**
     * @brief Read several ragged array attributes, one array per attribute and selected prim.
     * @details Each selected prim is read through one selection for all of the attributes.
     * @param[in] attributeNames Names of the array attributes to read.
     * @param[in] indices        Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] allowMissing   Return an empty array for a prim without one of these attributes.
     * @return One list (shape @c (N,)) of arrays per attribute, in the order of @p attributeNames.
     */
    std::vector<std::vector<array::Array>> _getRaggedAttributes(const std::vector<std::string>& attributeNames,
                                                                const std::optional<array::Array>& indices,
                                                                bool allowMissing = false) const;

    /**
     * @brief Get the size of a ragged array attribute of every wrapped prim.
     * @param[in] attributeName Name of the array attribute to measure.
     * @return Number of elements of the attribute array, one per wrapped prim.
     */
    std::vector<size_t> _getRaggedAttributeSizes(const std::string& attributeName) const;
};

} // namespace meshes
} // namespace prims
} // namespace client
} // namespace isaacsim
