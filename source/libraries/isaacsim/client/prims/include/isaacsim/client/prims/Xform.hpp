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

#include <isaacsim/client/prims/Prim.hpp>

namespace isaacsim
{
namespace client
{
namespace prims
{

/**
 * @class Xform
 * @brief High-level wrapper over one or more USD Xform prims for transform and visibility operations.
 * @details
 * Extends Prim with pose (position/orientation) and scale management in both world and local
 * frames, and visibility control.
 *
 * Poses and scales are computed in the client from the transform attributes OVStage stores, which every context
 * serves: the local matrix @c omni:xform, the world matrix @c omni:fabric:worldMatrix, and @c omni:resetXformStack.
 * Setters read the current matrices, replace the given components, and write @c omni:xform, so they work through a
 * simulation's data as well as on a stage. Shear in a transform is not preserved by a setter, the orientation of a
 * sheared transform is the rotation nearest to its axes, and a mirroring transform reads as a negative scale on every
 * axis.
 *
 * @note Transformation operations on non-root articulation links are not supported.
 */
class ISAACSIM_CLIENT_PRIMS_API Xform : public Prim
{
public:
    /**
     * @brief Construct an Xform wrapper over existing prims.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths Single path or list of paths to existing USD Xformable prims.
     *                  May include regular expressions.
     * @throws std::runtime_error if a path does not correspond to an existing USD Xformable prim (a prim whose type
     *         is or derives from @c Xformable).
     */
    Xform(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths);
    ~Xform() override = default;

    /**
     * @brief Define new USD Xform prims and wrap them.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths Single path or list of paths to non-existing prims.
     * @return Wrapper over the defined prims.
     * @throws std::runtime_error if a path corresponds to an existing prim or is invalid.
     * @note Resets the transform operation order of the new prims (see resetXformOpProperties()), so it requires
     *       the OpenUSD backend. The derived classes' @c define methods do the same.
     */
    static Xform define(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths);

    /**
     * @brief Check whether the prims at the given paths are of the type handled by this class.
     * @details As the base class of all transformable prims, this method tests for the
     *          @c UsdGeomXformable schema, which every shape, light, camera and mesh derives from.
     *          A @c true flag therefore does not imply the prim is a plain @c Xform; use the
     *          subclass-specific @c areOfType to narrow it down.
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
     * @brief Set the authored visibility of the selected prims.
     * @details Authors the @c visibility attribute: @c true writes @c inherited and @c false writes @c invisible.
     *          A prim set to @c true stays invisible when an ancestor is invisible.
     * @param[in] visibilities Boolean flags (shape @c (N,1)). @c true authors @c inherited, @c false authors
     *                         @c invisible. Broadcast rules apply for smaller inputs.
     * @param[in] indices      Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setVisibilities(const array::Array& visibilities,
                         const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the authored visibility of the selected prims.
     * @details Reads the authored @c visibility attribute, not the visibility computed from ancestors, so a prim
     *          under an invisible ancestor reads @c true.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Boolean flags (shape @c (N,1)): @c false where the attribute is @c invisible, @c true otherwise.
     * @note On OVStage, which applies no schema defaults, a value that was never written throws
     *       interfaces::StatusError; OpenUSD returns the schema default.
     */
    array::Array getVisibilities(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Bind materials to the selected prims.
     * @details Applies the @c MaterialBindingAPI schema and authors the binding relationship of the given purpose:
     *          @c material:binding for @c "all" (USD's all-purpose binding, for visual and non-visual materials) or
     *          @c material:binding:physics for @c "physics" (physics materials). To bind one material for both
     *          rendering and physics, call this method once per purpose.
     * @param[in] materials             Wrapper over the USD Material prims to bind: one material (broadcast to all
     *                                  selected prims) or one material per selected prim.
     * @param[in] purpose               Binding purpose: @c "all" or @c "physics".
     * @param[in] weakerThanDescendants Boolean flags indicating whether descendant bindings take precedence
     *                                  (shape @c (N,1) or @c (N,)), authored as the @c bindMaterialAs metadata of the
     *                                  binding relationship. A single flag applies to every selected prim. If omitted,
     *                                  the authored binding strength is left unchanged.
     * @param[in] indices               Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if @p purpose is neither @c "all" nor @c "physics", if @p materials wraps
     *         neither one prim nor one prim per selected prim, if a wrapped prim is not a USD Material, or if
     *         @p weakerThanDescendants holds neither one boolean flag nor one per selected prim. Invalid
     *         arguments leave the prims untouched.
     * @throws std::out_of_range if an index is out of range. Nothing is authored.
     * @throws interfaces::StatusError with StatusCode::eNotSupported if @p weakerThanDescendants is given and the
     *         context does not support property metadata. The binding is authored before the strength, so it is kept.
     */
    void bindMaterials(const Prim& materials,
                       const std::string& purpose = "all",
                       const std::optional<array::Array>& weakerThanDescendants = std::nullopt,
                       const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the paths of the materials directly bound to the selected prims.
     * @details Inherited bindings (authored on ancestor prims) are not resolved.
     * @param[in] purpose Binding purpose: @c "all" or @c "physics".
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Material paths, one per selected prim (an empty string if the prim has no binding of @p purpose).
     * @throws std::invalid_argument if @p purpose is neither @c "all" nor @c "physics".
     */
    std::vector<std::string> getBoundMaterials(const std::string& purpose = "all",
                                               const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the world-frame poses (positions and orientations) of the selected prims.
     * @param[in] indices        Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] rotationFormat Component order of the returned quaternions: @c "xyzw" or @c "wxyz".
     * @return A pair of (positions, orientations). Positions have shape @c (N,3);
     *         orientations are quaternions in @p rotationFormat order with shape @c (N,4).
     * @throws std::invalid_argument if @p rotationFormat is neither @c "xyzw" nor @c "wxyz".
     * @throws interfaces::StatusError if the context cannot read the transform attributes.
     */
    virtual std::tuple<array::Array, array::Array> getWorldPoses(const std::optional<array::Array>& indices = std::nullopt,
                                                                 const std::string& rotationFormat = "xyzw") const;

    /**
     * @brief Get the local-frame poses (translations and orientations) of the selected prims.
     * @param[in] indices        Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] rotationFormat Component order of the returned quaternions: @c "xyzw" or @c "wxyz".
     * @return A pair of (translations, orientations). Translations have shape @c (N,3);
     *         orientations are quaternions in @p rotationFormat order with shape @c (N,4).
     * @throws std::invalid_argument if @p rotationFormat is neither @c "xyzw" nor @c "wxyz".
     * @throws interfaces::StatusError if the context cannot read the transform attributes.
     */
    std::tuple<array::Array, array::Array> getLocalPoses(const std::optional<array::Array>& indices = std::nullopt,
                                                         const std::string& rotationFormat = "xyzw") const;

    /**
     * @brief Get the local scales of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Scale values (shape @c (N,3)).
     * @throws interfaces::StatusError if the context cannot read the transform attributes.
     */
    array::Array getLocalScales(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the local scales of the selected prims.
     * @param[in] scales  Scale values to apply (shape @c (N,3)). Broadcast rules apply for smaller inputs.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if a value holds neither one row nor one row per selected prim.
     * @throws interfaces::StatusError if the context cannot read or write the transform attributes, for example
     *         on the OpenUSD backend if a prim lacks the canonical transform operation order.
     */
    void setLocalScales(const array::Array& scales, const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the local-frame poses (translations and/or orientations) of the selected prims.
     * @details At least one of @p translations or @p orientations must be provided.
     *          This method teleports prims to the specified poses. The local scale is kept.
     * @param[in] translations   Local-frame translations (shape @c (N,3)). Optional.
     * @param[in] orientations   Orientations as quaternions in @p rotationFormat order (shape @c (N,4)). Optional.
     * @param[in] indices        Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] rotationFormat Component order of @p orientations: @c "xyzw" or @c "wxyz".
     * @throws std::invalid_argument if @p rotationFormat is neither @c "xyzw" nor @c "wxyz", or if both
     *         @p translations and @p orientations are omitted.
     * @throws std::invalid_argument if a value holds neither one row nor one row per selected prim.
     * @throws interfaces::StatusError if the context cannot read or write the transform attributes, for example
     *         on the OpenUSD backend if a prim lacks the canonical transform operation order.
     */
    void setLocalPoses(const std::optional<array::Array>& translations = std::nullopt,
                       const std::optional<array::Array>& orientations = std::nullopt,
                       const std::optional<array::Array>& indices = std::nullopt,
                       const std::string& rotationFormat = "xyzw") const;

    /**
     * @brief Set the world-frame poses (positions and/or orientations) of the selected prims.
     * @details At least one of @p positions or @p orientations must be provided.
     *          This method teleports prims to the specified poses, keeping their local scale. When only
     *          @p positions are given and no selected ancestor moves, only the local translation changes. A selected
     *          descendant of another selected prim reaches its own given pose, and a prim that resets the transform
     *          stack gets its world pose as its local one.
     * @param[in] positions      World-frame positions (shape @c (N,3)). Optional.
     * @param[in] orientations   Orientations as quaternions in @p rotationFormat order (shape @c (N,4)). Optional.
     * @param[in] indices        Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] rotationFormat Component order of @p orientations: @c "xyzw" or @c "wxyz".
     * @throws std::invalid_argument if @p rotationFormat is neither @c "xyzw" nor @c "wxyz", or if both
     *         @p positions and @p orientations are omitted.
     * @throws std::invalid_argument if a value holds neither one row nor one row per selected prim.
     * @throws interfaces::StatusError if the context cannot read or write the transform attributes, for example
     *         on the OpenUSD backend if a prim lacks the canonical transform operation order.
     * @throws std::runtime_error if the world transform of a prim's parent, or of a selected ancestor, is singular.
     */
    virtual void setWorldPoses(const std::optional<array::Array>& positions = std::nullopt,
                               const std::optional<array::Array>& orientations = std::nullopt,
                               const std::optional<array::Array>& indices = std::nullopt,
                               const std::string& rotationFormat = "xyzw") const;

    /**
     * @brief Normalize the xformOp stack of all wrapped prims to the standard translate/orient/scale order.
     * @details Writes the context's @c xform:op-order:reset attribute, which removes unsupported or redundant
     *          xformOp attributes and leaves @c xformOp:translate, @c xformOp:orient, and @c xformOp:scale in
     *          @c xformOpOrder, in that order.
     * @warning The pose is not preserved: rotation and matrix values held by removed ops are discarded, and suffixed
     *          ops such as @c xformOp:translate:pivot drop out of @c xformOpOrder.
     * @throws interfaces::StatusError if the context does not support the @c xform:op-order:reset attribute or
     *         the write fails.
     */
    void resetXformOpProperties() const;

protected:
    /**
     * @brief Wraps existing prims, checking that each one is of the given schema type.
     * @param[in] context  Simulation context retained by the wrapper.
     * @param[in] paths    Single path or list of paths. May include regular expressions.
     * @param[in] typeName USD schema type name every wrapped prim must be. If omitted, the prim types are not
     *                     checked.
     * @throws std::runtime_error if a path does not correspond to an existing prim, or a prim is not of
     *         @p typeName.
     */
    Xform(std::shared_ptr<interfaces::IContext> context,
          const interfaces::Paths& paths,
          const std::optional<std::string>& typeName);

    /**
     * @brief Resolves colors to one RGB triple per selected prim.
     * @param[in] colors  Normalized RGB colors (shape @c (N,3)), a single color token, or a list of them (shape
     *                    @c (N,)). Tokens are resolved by @c isaacsim::common::string::resolveColor, so they include
     *                    hex codes and X11/CSS4 color names; the alpha channel is ignored. Numeric values follow
     *                    broadcast rules, so a flat input describes a single color shared by every prim: an RGB
     *                    triple, or a single component spread over the three channels.
     * @param[in] indices Indices of prims to select. If omitted, all wrapped prims are selected.
     * @return Colors (shape @c (N,3)), one row per selected prim.
     * @throws std::invalid_argument if a color token is not recognized, or if the colors cannot be broadcast to the
     *         number of selected prims.
     */
    array::Array _resolveColors(const ColorType& colors, const std::optional<array::Array>& indices) const;

    /**
     * @brief Authors one constant display color (@c primvars:displayColor) per selected prim.
     * @details The interpolation of the primvar is set to @c constant where the context supports property
     *          metadata. An empty selection writes nothing.
     * @param[in] colors  Colors as accepted by @ref _resolveColors.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if a color token is not recognized, or if the colors cannot be broadcast to the
     *         number of selected prims.
     */
    void _setDisplayColors(const ColorType& colors, const std::optional<array::Array>& indices) const;
};

} // namespace prims
} // namespace client
} // namespace isaacsim
