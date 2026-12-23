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

#include <isaacsim/client/prims/shapes/Shape.hpp>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace shapes
{

/**
 * @class Capsule
 * @brief Wrapper over one or more USD capsule geometry prims.
 * @details
 * A capsule is a cylinder with hemispherical end-caps. The @p heights parameter refers to
 * the length of the cylindrical section only; the overall length includes the two hemisphere radii.
 */
class ISAACSIM_CLIENT_PRIMS_API Capsule : public Shape
{
public:
    /**
     * @brief Construct a Capsule wrapper over existing prims.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths Single path or list of paths to existing USD Capsule prims.
     *                  May include regular expressions.
     * @throws std::runtime_error if a path does not correspond to an existing USD Capsule prim.
     */
    Capsule(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths);
    ~Capsule() override = default;

    /**
     * @brief Define new USD Capsule prims, optionally configure them, and wrap them.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths   Single path or list of paths to non-existing prims.
     * @param[in] radii   Initial hemisphere radii in scene units (shape @c (N,1)). Optional.
     * @param[in] heights Initial cylindrical section heights in scene units (shape @c (N,1)). Optional.
     * @param[in] axes    Alignment axis per capsule (@c "X", @c "Y", or @c "Z"). Single value or list. Optional.
     * @param[in] colors  Initial display colors, as accepted by @c setDisplayColors. Optional.
     * @return Wrapper over the defined prims.
     * @throws std::runtime_error if a path corresponds to an existing prim or is invalid.
     * @throws std::invalid_argument if an axis or color token is invalid, in which case the prims are already
     *         defined.
     */
    static Capsule define(const std::shared_ptr<interfaces::IContext>& context,
                          const interfaces::Paths& paths,
                          const std::optional<array::Array>& radii = std::nullopt,
                          const std::optional<array::Array>& heights = std::nullopt,
                          const std::optional<std::variant<std::string, std::vector<std::string>>>& axes = std::nullopt,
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
     * @brief Set the hemisphere radii (in scene units) of the selected capsule prims.
     * @param[in] radii   Radius values (shape @c (N,1)). Broadcast rules apply.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if @p radii holds neither one value nor one per selected prim.
     * @throws interfaces::StatusError if the context refuses the edit (see the class notes).
     */
    void setRadii(const array::Array& radii, const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the hemisphere radii (in scene units) of the selected capsule prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Radius values (shape @c (N,1)).
     */
    array::Array getRadii(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the cylindrical section heights (in scene units) of the selected capsule prims.
     * @param[in] heights Height values (shape @c (N,1)). Broadcast rules apply.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if @p heights holds neither one value nor one per selected prim.
     * @throws interfaces::StatusError if the context refuses the edit (see the class notes).
     */
    void setHeights(const array::Array& heights, const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the cylindrical section heights (in scene units) of the selected capsule prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Height values (shape @c (N,1)).
     */
    array::Array getHeights(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the alignment axes of the selected capsule prims.
     * @param[in] axes    Axis tokens (@c "X", @c "Y", or @c "Z", in either case). Single value or list; broadcast
     *                    rules apply.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if an axis token is invalid, or @p axes holds neither one value nor one per
     *         selected prim. Nothing is authored.
     * @throws interfaces::StatusError if the context refuses the edit (see the class notes).
     */
    void setAxes(const std::variant<std::string, std::vector<std::string>>& axes,
                 const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the alignment axes of the selected capsule prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Axis token strings, one per selected prim.
     */
    std::vector<std::string> getAxes(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Update the USD extent attribute of the selected capsule prims to match their current geometry.
     * @details The geometry setters write the bounds themselves; call this method after authoring geometry
     *          attributes by other means.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void updateExtents(const std::optional<array::Array>& indices = std::nullopt) const override;
};

} // namespace shapes
} // namespace prims
} // namespace client
} // namespace isaacsim
