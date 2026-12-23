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
 * @class OmniPbrMaterial
 * @brief Wrapper over one or more USD Material prims driven by an OmniPBR MDL shader.
 * @details The shader of each material is an MDL shader of the @c OmniPBR.mdl module. Supported shader inputs cover
 *          the albedo (e.g. @c diffuse_color_constant, @c diffuse_texture), reflectivity (e.g.
 *          @c reflection_roughness_constant, @c metallic_constant), ambient occlusion, emission, opacity, normal,
 *          UV and round-edge properties of the OmniPBR material.
 */
class ISAACSIM_CLIENT_PRIMS_API OmniPbrMaterial : public VisualMaterial
{
public:
    /**
     * @brief Construct an OmniPbrMaterial wrapper over existing USD Material prims, without modifying them.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths Single path or list of paths to existing OmniPBR material prims.
     *                  May include regular expressions.
     * @throws std::runtime_error if a path does not correspond to an existing OmniPBR material prim.
     */
    OmniPbrMaterial(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths);
    ~OmniPbrMaterial() override = default;

    /**
     * @brief Define new USD Material prims, each with a child OmniPBR MDL Shader prim named @c Shader connected to
     *        the material's MDL surface, volume and displacement outputs, and wrap them.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths Single path or list of paths to non-existing prims.
     * @return Wrapper over the defined prims.
     * @throws std::runtime_error if a path corresponds to an existing prim or is invalid.
     */
    static OmniPbrMaterial define(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths);

    /**
     * @brief Check whether the prims at the given paths are of the type handled by this class.
     * @details Tests for USD Material prims whose surface shader is a OmniPBR shader.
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
