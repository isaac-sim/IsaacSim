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
namespace render
{

/**
 * @brief Batched wrapper over USD RenderVar prims.
 * @details Construction wraps existing prims without authoring opinions. Use define() to create prims.
 *          Setters support broadcasting and optional selection indices. Renderer-specific properties
 *          remain accessible through Prim. These APIs author scene description; they do not start rendering.
 */
class ISAACSIM_CLIENT_PRIMS_API RenderVar : public Prim
{
public:
    /**
     * @brief Wrap existing RenderVar prims without changing them.
     * @param[in] context Non-null simulation data context retained by the wrapper.
     * @param[in] paths Prim paths or regular expressions to resolve against the context.
     * @throws std::invalid_argument if the context is null.
     * @throws std::runtime_error if any path is missing or has the wrong schema type.
     */
    RenderVar(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths);

    /**
     * @brief Define new RenderVar prims and wrap them.
     * @param[in] context Non-null simulation data context retained by the wrapper.
     * @param[in] paths One or more literal paths to new prims.
     * @param[in] sourceNames Optional source names, one per prim. A string or one-element list broadcasts.
     * @return Wrapper over the defined prims.
     * @throws std::runtime_error if a path is invalid or already exists.
     * @throws std::invalid_argument if the source name count does not match the prim count and is not one.
     */
    static RenderVar define(
        const std::shared_ptr<interfaces::IContext>& context,
        const interfaces::Paths& paths,
        const std::optional<std::variant<std::string, std::vector<std::string>>>& sourceNames = std::nullopt);

    /**
     * @brief Check whether resolved prims conform to the RenderVar schema.
     * @param[in] context Non-null simulation data context.
     * @param[in] paths Prim paths or regular expressions to resolve against the context.
     * @return Boolean array of shape (N, 1), on the CPU.
     * @throws std::runtime_error if any path does not resolve to an existing prim.
     */
    static array::Array areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths);

    /**
     * @brief Set data types on selected prims.
     * @param[in] dataTypes Render variable data type tokens, such as color3f or float. A single value broadcasts to
     * all selected prims.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     * @throws std::invalid_argument if @p dataTypes is a list holding neither one value nor one value per selected
     *         prim.
     */
    void setDataTypes(const std::variant<std::string, std::vector<std::string>>& dataTypes,
                      const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get data types on selected prims.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     * @return Render variable data type tokens, such as color3f or float. One value per selected prim.
     */
    std::vector<std::string> getDataTypes(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set source names on selected prims.
     * @param[in] sourceNames Renderer source names or expressions. A single value broadcasts to all selected prims.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     * @throws std::invalid_argument if @p sourceNames is a list holding neither one value nor one value per selected
     *         prim.
     */
    void setSourceNames(const std::variant<std::string, std::vector<std::string>>& sourceNames,
                        const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get source names on selected prims.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     * @return Renderer source names or expressions. One value per selected prim.
     */
    std::vector<std::string> getSourceNames(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set source types on selected prims.
     * @param[in] sourceTypes Source interpretation tokens, such as raw, primvar, lpe, or intrinsic. A single value
     * broadcasts to all selected prims.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     * @throws std::invalid_argument if @p sourceTypes is a list holding neither one value nor one value per selected
     *         prim.
     */
    void setSourceTypes(const std::variant<std::string, std::vector<std::string>>& sourceTypes,
                        const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get source types on selected prims.
     * @param[in] indices Indices to process, or all wrapped prims if omitted.
     * @return Source interpretation tokens, such as raw, primvar, lpe, or intrinsic. One value per selected prim.
     */
    std::vector<std::string> getSourceTypes(const std::optional<array::Array>& indices = std::nullopt) const;
};

} // namespace render
} // namespace prims
} // namespace client
} // namespace isaacsim
