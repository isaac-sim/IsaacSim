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

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace shapes
{

/**
 * @class Shape
 * @brief Base class for USD geometry shape prim wrappers.
 * @details
 * Extends Xform with display color control and the @c updateExtents interface that concrete shape subclasses
 * implement to recompute USD extents from stored geometry.
 *
 * Geometry setters derive the extent from the requested values and use the other dimensions as read: during a run, a
 * dimension written earlier in the same step is not seen yet. They submit the edit and its derived value together;
 * where the context cannot take them together, they write the edit, then the derived value. During a run, a second
 * dependent setter on one prim before a step is refused whole with WRITE_CONFLICT. Exception: called from inside the
 * caller's own participant activation, or through a UsdContext attached to a running stage, its edit can be stored
 * while its bounds are refused. The WRITE_CONFLICT refusal holds only when both setters land in the same step: while
 * another thread steps the simulation, a step can complete between them, and the second setter's bounds then use the
 * other dimensions from before the first setter. Pause, or write the dimensions with the extent through a view. During
 * a run, host code takes one value per selected prim; a single value for several prims is refused. A remote client
 * sends the edit and its bounds as one request, within the host's request-size limit; split larger selections. The
 * bounds follow the requested values; a stronger layer opinion on, or a non-schema stored type of, the edited attribute
 * is not supported.
 */
class ISAACSIM_CLIENT_PRIMS_API Shape : public Xform
{
public:
    ~Shape() override = default;

    /** @brief Abstract base: define prims through a concrete subclass (e.g. @c Cube::define) instead. */
    static void define(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths) = delete;

    /**
     * @brief Check whether the prims at the given paths are of the type handled by this class.
     * @details As the base class of all shapes, this method tests for the @c UsdGeomGprim schema.
     *          Since @c Gprim is also the base of other geometry types (e.g. @c Mesh, @c Points),
     *          a @c true flag does not imply the prim can be wrapped by a concrete Shape subclass;
     *          use the subclass-specific @c areOfType for that.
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
     * @details The shape-specific setters do not call this method. Use it after authoring geometry outside them.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    virtual void updateExtents(const std::optional<array::Array>& indices = std::nullopt) const = 0;

protected:
    /**
     * @brief Construct a Shape wrapper over existing prims.
     * @param[in] context  Simulation context retained by the wrapper.
     * @param[in] paths    Single path or list of paths to existing USD shape prims.
     * @param[in] typeName USD geometry type name every wrapped prim must be.
     * @throws std::runtime_error if a path does not correspond to an existing prim of type @p typeName.
     */
    Shape(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths, const std::string& typeName);

    /**
     * @brief Reads the alignment axes of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Axis tokens, one per selected prim.
     */
    std::vector<std::string> _getAxes(const std::optional<array::Array>& indices) const;
};

} // namespace shapes
} // namespace prims
} // namespace client
} // namespace isaacsim
