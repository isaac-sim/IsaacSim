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

#include <cstdint>
#include <optional>
#include <string>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace render
{

/**
 * @brief Batched wrapper over USD RenderProduct prims.
 * @details Construction wraps existing prims without authoring opinions. Use define() to create prims.
 *          Setters support broadcasting and optional selection indices. Renderer-specific properties
 *          remain accessible through Prim. These APIs author scene description; they do not start rendering.
 */
class ISAACSIM_CLIENT_PRIMS_API RenderProduct : public Prim
{
public:
    /**
     * @brief Wrap existing RenderProduct prims without changing them.
     * @param[in] context Non-null simulation data context retained by the wrapper.
     * @param[in] paths Prim paths or regular expressions to resolve against the context.
     * @throws std::invalid_argument if the context is null.
     * @throws std::runtime_error if any path is missing or has the wrong schema type.
     */
    RenderProduct(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths);

    /**
     * @brief Define new RenderProduct prims and wrap them.
     * @param[in] context Non-null simulation data context retained by the wrapper.
     * @param[in] paths One or more literal paths to new prims.
     * @param[in] sourceNames Optional RenderVar source names. A flat list applies to every product; a nested list
     * supplies one list per product, or one list to broadcast. Each name must be a unique valid child prim name
     * within its product. Child RenderVars are created in order and connected through orderedVars.
     * @param[in] appliedSchemas API schemas to apply to every product. Omission applies IsaacSensorPublicationAPI.
     * An empty list applies no API schemas. An explicit list replaces the default.
     * Use SchemaName:instance for a multiple-apply schema. Child RenderVars do not receive these schemas.
     * @return Wrapper over the defined prims.
     * @throws std::runtime_error if a path is invalid, already exists, or a requested schema cannot be applied.
     * @throws interfaces::StatusError if the context fails to define prims or apply schemas.
     * @throws std::invalid_argument if source names or their batch size are invalid.
     */
    static RenderProduct define(
        const std::shared_ptr<interfaces::IContext>& context,
        const interfaces::Paths& paths,
        const std::optional<std::variant<std::vector<std::string>, std::vector<std::vector<std::string>>>>& sourceNames =
            std::nullopt,
        const std::optional<std::vector<std::string>>& appliedSchemas = std::nullopt);

    /**
     * @brief Check whether resolved prims conform to the RenderProduct schema.
     * @param[in] context Non-null simulation data context.
     * @param[in] paths Prim paths or regular expressions to resolve against the context.
     * @return Boolean array of shape (N, 1), on the CPU.
     * @throws std::runtime_error if any path does not resolve to an existing prim.
     */
    static array::Array areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths);

    /**
     * @brief Set product names on selected prims.
     * @param[in] productNames Output product names, passed unchanged to the renderer. A single value broadcasts to all
     * selected prims.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     * @throws std::invalid_argument if @p productNames is a list holding neither one value nor one value per selected
     *         prim.
     */
    void setProductNames(const std::variant<std::string, std::vector<std::string>>& productNames,
                         const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get product names on selected prims.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     * @return Output product names, passed unchanged to the renderer. One value per selected prim.
     */
    std::vector<std::string> getProductNames(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set product types on selected prims.
     * @param[in] productTypes Product type tokens, such as raster or deepRaster. A single value broadcasts to all
     * selected prims.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     * @throws std::invalid_argument if @p productTypes is a list holding neither one value nor one value per selected
     *         prim.
     */
    void setProductTypes(const std::variant<std::string, std::vector<std::string>>& productTypes,
                         const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get product types on selected prims.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     * @return Product type tokens, such as raster or deepRaster. One value per selected prim.
     */
    std::vector<std::string> getProductTypes(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set resolutions on selected prims.
     * @param[in] resolutions Pixel resolutions in USD order (width, height), shape (N, 2). A single value broadcasts
     * to all selected prims.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     * @throws std::invalid_argument if a component is not a positive 32-bit integer.
     */
    void setResolutions(const array::Array& resolutions, const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get resolutions on selected prims.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     * @return Pixel resolutions in USD order (width, height), shape (N, 2). One value per selected prim.
     */
    array::Array getResolutions(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set pixel aspect ratios on selected prims.
     * @param[in] pixelAspectRatios Pixel width divided by pixel height, shape (N, 1). A single value broadcasts to all
     * selected prims.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     * @throws std::invalid_argument if a ratio is not a finite positive float.
     */
    void setPixelAspectRatios(const array::Array& pixelAspectRatios,
                              const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get pixel aspect ratios on selected prims.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     * @return Pixel width divided by pixel height, shape (N, 1). One value per selected prim.
     */
    array::Array getPixelAspectRatios(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set aspect ratio conform policies on selected prims.
     * @param[in] policies Camera aperture fitting policy tokens. A single value broadcasts to all selected prims.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     * @throws std::invalid_argument if @p policies is a list holding neither one value nor one value per selected
     *         prim.
     */
    void setAspectRatioConformPolicies(const std::variant<std::string, std::vector<std::string>>& policies,
                                       const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get aspect ratio conform policies on selected prims.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     * @return Camera aperture fitting policy tokens. One value per selected prim.
     */
    std::vector<std::string> getAspectRatioConformPolicies(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set data windows ndc on selected prims.
     * @param[in] dataWindows Normalized render windows (xmin, ymin, xmax, ymax), shape (N, 4). A single value
     * broadcasts to all selected prims.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     */
    void setDataWindowsNdc(const array::Array& dataWindows,
                           const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get data windows ndc on selected prims.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     * @return Normalized render windows (xmin, ymin, xmax, ymax), shape (N, 4). One value per selected prim.
     */
    array::Array getDataWindowsNdc(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set disabled depth of field on selected prims.
     * @param[in] disabled Flags that disable depth of field, shape (N, 1). A single value broadcasts to all selected
     * prims.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     */
    void setDisabledDepthOfField(const array::Array& disabled,
                                 const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get disabled depth of field on selected prims.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     * @return Flags that disable depth of field, shape (N, 1). One value per selected prim.
     */
    array::Array getDisabledDepthOfField(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set disabled motion blur on selected prims.
     * @param[in] disabled Flags that disable motion blur, shape (N, 1). A single value broadcasts to all selected
     * prims.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     */
    void setDisabledMotionBlur(const array::Array& disabled,
                               const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get disabled motion blur on selected prims.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     * @return Flags that disable motion blur, shape (N, 1). One value per selected prim.
     */
    array::Array getDisabledMotionBlur(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set one camera target per selected product.
     * @param[in] cameraPaths Absolute camera prim paths. One string or a one-element list broadcasts.
     *                        An empty string clears the camera relationship. Targets may be defined later.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     * @throws std::invalid_argument if @p cameraPaths is a list holding neither one path nor one path per selected
     *         prim.
     */
    void setCameraPaths(const std::variant<std::string, std::vector<std::string>>& cameraPaths,
                        const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the camera target for each selected product.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     * @return One path per product; an empty string means no camera target.
     * @throws std::runtime_error if a product has more than one camera target.
     */
    std::vector<std::string> getCameraPaths(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Replace the ordered render variable targets of selected products.
     * @param[in] varPaths One list of absolute RenderVar prim paths per product. A single list broadcasts.
     *                     An empty inner list clears targets. Targets may be defined later.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     */
    void setOrderedVarPaths(const std::vector<std::vector<std::string>>& varPaths,
                            const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set how sensor participants serve the selected products, applying IsaacSensorPublicationAPI.
     * @details Applies IsaacSensorPublicationAPI to each selected product, then authors each given attribute of it. An
     *          omitted attribute keeps its value, and when every attribute is omitted, nothing is authored.
     * @param[in] provider Provider token, authored as @c isaac:sensor:provider: the key of the sensor participant
     *                     provider that serves the products, such as a renderer's ID.
     * @param[in] host Host whose sensor participant serves the products, authored as @c isaac:sensor:host.
     * @param[in] enabled Whether sensor participants serve the products, authored as @c isaac:sensor:enabled.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     * @throws std::out_of_range if an index is out of range.
     * @throws std::runtime_error if the context cannot apply IsaacSensorPublicationAPI to a selected product.
     * @throws interfaces::StatusError if the context fails to apply the API or to author an attribute.
     */
    void setPublication(const std::optional<std::string>& provider = std::nullopt,
                        std::optional<uint32_t> host = std::nullopt,
                        std::optional<bool> enabled = std::nullopt,
                        const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the ordered render variable targets of selected products.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     * @return One list of target paths per selected product, in authored order.
     */
    std::vector<std::vector<std::string>> getOrderedVarPaths(const std::optional<array::Array>& indices = std::nullopt) const;
};

} // namespace render
} // namespace prims
} // namespace client
} // namespace isaacsim
