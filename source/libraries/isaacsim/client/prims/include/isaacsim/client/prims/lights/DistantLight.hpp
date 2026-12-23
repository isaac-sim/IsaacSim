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

#include <isaacsim/client/prims/lights/Light.hpp>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace lights
{

/**
 * @class DistantLight
 * @brief Wrapper over one or more USD distant (directional) light prims.
 * @details
 * A distant light simulates illumination from an infinitely far source, such as the sun.
 * The @p angles parameter controls the angular diameter of the source, which affects the
 * softness of shadows.
 */
class ISAACSIM_CLIENT_PRIMS_API DistantLight : public Light
{
public:
    /**
     * @brief Construct a DistantLight wrapper over existing prims.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths Single path or list of paths to existing USD DistantLight prims.
     *                  May include regular expressions.
     * @throws std::runtime_error if a path does not correspond to an existing USD DistantLight prim.
     */
    DistantLight(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths);
    ~DistantLight() override = default;

    /**
     * @brief Define new USD DistantLight prims, optionally configure them, and wrap them.
     * @param[in] context     Simulation context retained by the wrapper.
     * @param[in] paths       Single path or list of paths to non-existing prims.
     * @param[in] angles      Initial angular diameters in degrees (shape @c (N,1)). Optional.
     * @param[in] intensities Initial intensities (shape @c (N,1)). Optional.
     * @param[in] colors      Initial emitted colors, as accepted by @c setColors. Optional.
     * @return Wrapper over the defined prims.
     * @throws std::runtime_error if a path corresponds to an existing prim or is invalid.
     * @throws std::invalid_argument if a color token is not recognized, in which case the prims are already defined.
     */
    static DistantLight define(const std::shared_ptr<interfaces::IContext>& context,
                               const interfaces::Paths& paths,
                               const std::optional<array::Array>& angles = std::nullopt,
                               const std::optional<array::Array>& intensities = std::nullopt,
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
     * @brief Set the angular diameters (in degrees) of the selected distant light prims.
     * @param[in] angles  Angular diameter values in degrees (shape @c (N,1)). Broadcast rules apply.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setAngles(const array::Array& angles, const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the angular diameters (in degrees) of the selected distant light prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Angular diameter values in degrees (shape @c (N,1)).
     */
    array::Array getAngles(const std::optional<array::Array>& indices = std::nullopt) const;
};

} // namespace lights
} // namespace prims
} // namespace client
} // namespace isaacsim
