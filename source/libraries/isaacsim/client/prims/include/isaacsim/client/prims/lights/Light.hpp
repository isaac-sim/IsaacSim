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
namespace lights
{

/**
 * @class Light
 * @brief Base class for USD light prim wrappers.
 * @details
 * Extends Xform with common UsdLux light attributes: intensity, exposure, diffuse/specular
 * multipliers, power normalization, color, and color-temperature control.
 * All set/get methods operate in batch over the wrapped prims and accept an optional @p indices
 * parameter to restrict processing to a subset.
 */
class ISAACSIM_CLIENT_PRIMS_API Light : public Xform
{
public:
    ~Light() override = default;

    /** @brief Abstract base: define prims through a concrete subclass (e.g. @c SphereLight::define) instead. */
    static void define(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths) = delete;

    /**
     * @brief Check whether the prims at the given paths are of the type handled by this class.
     * @details As the base class of all lights, this method tests for the applied @c UsdLuxLightAPI
     *          schema rather than for a typed schema. A @c true flag does not imply the prim can be
     *          wrapped by a concrete Light subclass; use the subclass-specific @c areOfType for that.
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
     * @brief Set the intensities (linear power scale) of the selected light prims.
     * @param[in] intensities Intensity values (shape @c (N,1)). Broadcast rules apply.
     * @param[in] indices     Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setIntensities(const array::Array& intensities, const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the intensities (linear power scale) of the selected light prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Intensity values (shape @c (N,1)).
     */
    array::Array getIntensities(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the exposures (power-of-2 exponential power scale) of the selected light prims.
     * @param[in] exposures Exposure values in stops (shape @c (N,1)). Broadcast rules apply.
     * @param[in] indices   Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setExposures(const array::Array& exposures, const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the exposures (power-of-2 exponential power scale) of the selected light prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Exposure values in stops (shape @c (N,1)).
     */
    array::Array getExposures(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the diffuse and/or specular response multipliers of the selected light prims.
     * @param[in] diffuseMultipliers  Diffuse multiplier values (shape @c (N,1)). Optional.
     * @param[in] specularMultipliers Specular multiplier values (shape @c (N,1)). Optional.
     * @param[in] indices             Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if both @p diffuseMultipliers and @p specularMultipliers are omitted.
     */
    void setMultipliers(const std::optional<array::Array>& diffuseMultipliers = std::nullopt,
                        const std::optional<array::Array>& specularMultipliers = std::nullopt,
                        const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the diffuse and specular response multipliers of the selected light prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return A pair of (diffuseMultipliers, specularMultipliers), each of shape @c (N,1).
     */
    std::tuple<array::Array, array::Array> getMultipliers(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Enable or disable power normalization by surface area for the selected light prims.
     * @details When enabled, total emitted power is held constant regardless of the light's size.
     * @param[in] enabled Boolean flags (shape @c (N,1)). Broadcast rules apply.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setEnabledNormalizations(const array::Array& enabled,
                                  const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the enabled state of power normalization for the selected light prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Boolean flags (shape @c (N,1)).
     */
    array::Array getEnabledNormalizations(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Enable or disable color-temperature mode for the selected light prims.
     * @details When enabled, the light color is derived from the color temperature rather than
     *          the color attribute.
     * @param[in] enabled Boolean flags (shape @c (N,1)). Broadcast rules apply.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setEnabledColorTemperatures(const array::Array& enabled,
                                     const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the enabled state of color-temperature mode for the selected light prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Boolean flags (shape @c (N,1)).
     */
    array::Array getEnabledColorTemperatures(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the color temperatures (in degrees Kelvin) of the selected light prims.
     * @note Takes effect only when color-temperature mode is enabled via @c setEnabledColorTemperatures.
     * @param[in] colorTemperatures Temperature values in Kelvin (shape @c (N,1)). Broadcast rules apply.
     * @param[in] indices           Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setColorTemperatures(const array::Array& colorTemperatures,
                              const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the color temperatures (in degrees Kelvin) of the selected light prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Temperature values in Kelvin (shape @c (N,1)).
     */
    array::Array getColorTemperatures(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the emitted light colors of the selected light prims.
     * @note When color-temperature mode is enabled, this value is combined with the
     *       color-temperature color.
     * @param[in] colors  Normalized RGB colors (shape @c (N,3)), a single color token, or a list of them (shape
     *                    @c (N,)). Tokens include hex codes and X11/CSS4 color names; the alpha channel is ignored.
     *                    Numeric values follow broadcast rules, so a flat input describes a single color shared by
     *                    every prim: an RGB triple, or a single component spread over the three channels.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if a color token is not recognized, or if the colors cannot be broadcast to the
     *         number of selected prims.
     */
    void setColors(const ColorType& colors, const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the emitted light colors of the selected light prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return RGB color values (shape @c (N,3)).
     */
    array::Array getColors(const std::optional<array::Array>& indices = std::nullopt) const;

protected:
    /**
     * @brief Construct a Light wrapper over existing prims.
     * @param[in] context  Simulation context retained by the wrapper.
     * @param[in] paths    Single path or list of paths to existing USD light prims.
     * @param[in] typeName USD light type name every wrapped prim must be.
     * @throws std::runtime_error if a path does not correspond to an existing prim of type @p typeName.
     */
    Light(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths, const std::string& typeName);

    /**
     * @brief Authors the light values that every concrete @c define method accepts, where given.
     * @param[in] intensities Intensities, as accepted by @ref setIntensities. Optional.
     * @param[in] colors      Colors, as accepted by @ref setColors. Optional.
     * @throws std::invalid_argument if a color token is not recognized, or if the colors cannot be broadcast to the
     *         number of wrapped prims.
     */
    void _setDefinedValues(const std::optional<array::Array>& intensities, const std::optional<ColorType>& colors) const;
};

} // namespace lights
} // namespace prims
} // namespace client
} // namespace isaacsim
