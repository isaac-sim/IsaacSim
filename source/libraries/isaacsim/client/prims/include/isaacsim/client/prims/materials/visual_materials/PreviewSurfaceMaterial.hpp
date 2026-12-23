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

#include <isaacsim/client/prims/materials/visual_materials/VisualMaterial.hpp>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace materials
{
namespace visual_materials
{

/**
 * @class PreviewSurfaceMaterial
 * @brief Wrapper over one or more USD Material prims driven by a USD Preview Surface shader.
 * @details The shader of each material has the @c info:id @c "UsdPreviewSurface". Supported shader inputs:
 *          @c diffuseColor, @c emissiveColor, @c specularColor, @c normal (3 components), @c useSpecularWorkflow
 *          (int), @c metallic, @c roughness, @c clearcoat, @c clearcoatRoughness, @c opacity, @c opacityThreshold,
 *          @c ior and @c displacement (float).
 */
class ISAACSIM_CLIENT_PRIMS_API PreviewSurfaceMaterial : public VisualMaterial
{
public:
    /**
     * @brief Construct a PreviewSurfaceMaterial wrapper over existing USD Material prims, without modifying them.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths Single path or list of paths to existing USD Preview Surface material prims.
     *                  May include regular expressions.
     * @throws std::runtime_error if a path does not correspond to an existing USD Preview Surface material prim.
     */
    PreviewSurfaceMaterial(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths);
    ~PreviewSurfaceMaterial() override = default;

    /**
     * @brief Define new USD Material prims, each with a child USD Preview Surface Shader prim named @c Shader
     *        connected to the material's surface and displacement outputs, and wrap them.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths Single path or list of paths to non-existing prims.
     * @return Wrapper over the defined prims.
     * @throws std::runtime_error if a path corresponds to an existing prim or is invalid.
     */
    static PreviewSurfaceMaterial define(const std::shared_ptr<interfaces::IContext>& context,
                                         const interfaces::Paths& paths);

    /**
     * @brief Check whether the prims at the given paths are of the type handled by this class.
     * @details Tests for USD Material prims whose surface shader is a USD Preview Surface shader.
     *          The paths are resolved against the context before being checked.
     *          Since this method is static, the returned array is always allocated on the CPU.
     * @param[in] context Simulation context the prims are checked in.
     * @param[in] paths Single path string or list of path strings. May include regular
     *                  expressions that are expanded against the context.
     * @return Boolean flags (dtype bool, shape @c (N,1)), one per resolved prim.
     * @throws std::runtime_error if the given paths do not correspond to existing prims.
     */
    static array::Array areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths);
};

} // namespace visual_materials
} // namespace materials
} // namespace prims
} // namespace client
} // namespace isaacsim
