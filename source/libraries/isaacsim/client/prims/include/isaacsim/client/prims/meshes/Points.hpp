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
 * @class Points
 * @brief Wrapper over one or more USD Points (point cloud) prims.
 * @details
 * The constructor wraps existing USD Points prims, while @c define creates new, empty ones and wraps them.
 * Points, normals, display colors and extents are inherited from PointBased; this class adds the per-point
 * widths and ids.
 *
 * Points attributes are ragged: each prim holds its own number of points. Accessors therefore take and
 * return one array per selected prim rather than a single batched array. All methods that accept an
 * @p indices parameter operate only on the prims at those positions; when @p indices is omitted, all wrapped
 * prims are processed. Where a method takes a list of arrays, a single-element list is broadcast to every
 * selected prim.
 */
class ISAACSIM_CLIENT_PRIMS_API Points : public PointBased
{
public:
    /**
     * @brief Construct a Points wrapper over existing prims.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths Single path or list of paths to existing USD Points prims.
     *                  May include regular expressions.
     * @throws std::runtime_error if a path does not correspond to an existing USD Points prim.
     */
    Points(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths);
    ~Points() override = default;

    /**
     * @brief Define new, empty USD Points prims and wrap them.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths   Single path or list of paths to non-existing prims.
     * @param[in] colors  Initial display colors, as accepted by @c setDisplayColors. Optional.
     * @return Wrapper over the defined prims.
     * @throws std::runtime_error if a path corresponds to an existing prim or is invalid.
     * @throws std::invalid_argument if a color token is not recognized, in which case the prims are already
     *         defined.
     */
    static Points define(const std::shared_ptr<interfaces::IContext>& context,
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
     * @brief Set the widths (diameters, in stage units) of the points of the selected prims and write their
     *        extents derived from the new widths.
     * @details USD interprets one width per point under the default @c vertex interpolation. A single width
     *          per prim applies to all of its points only once the interpolation of @c widths is set to
     *          @c constant, for example with @c setPropertyMetadata.
     * @param[in] widths  List (shape @c (N,)) of width arrays (shape @c (number of points,)).
     *                    Broadcast rules apply.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if @p widths holds neither one array nor one per selected prim.
     * @throws interfaces::StatusError if the context refuses the edit (see the class notes).
     */
    void setWidths(const std::vector<array::Array>& widths,
                   const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the widths (diameters, in stage units) of the points of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return List (shape @c (N,)) of width arrays (shape @c (number of widths,)).
     */
    std::vector<array::Array> getWidths(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the ids (stable identity of each point across time samples) of the selected prims.
     * @param[in] ids     List (shape @c (N,)) of id arrays (shape @c (number of points,)). Broadcast rules apply.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if @p ids holds neither one array nor one per selected prim.
     */
    void setIds(const std::vector<array::Array>& ids, const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the ids (stable identity of each point across time samples) of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return List (shape @c (N,)) of id arrays (shape @c (number of ids,)).
     */
    std::vector<array::Array> getIds(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Update the USD extent attribute of the selected prims to match their current points and widths.
     * @details Each point is padded by half of its width. A single width pads every point. When the number of
     *          widths matches neither one nor the number of points, every point is padded by half of the
     *          largest width, which keeps the extent conservative. Use this method after authoring geometry
     *          outside the point-based setters.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void updateExtents(const std::optional<array::Array>& indices = std::nullopt) const override;

protected:
    /**
     * @brief Compute the local bounds of the supplied points padded by the selected prims' widths.
     * @param[in] points List of XYZ point arrays, one per selected prim or one shared by every selected prim.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Minimum and maximum XYZ coordinates per prim with shape @c (N,2,3).
     */
    array::Array _computeExtents(const std::vector<array::Array>& points,
                                 const std::optional<array::Array>& indices) const override;
};

} // namespace meshes
} // namespace prims
} // namespace client
} // namespace isaacsim
