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

#include "../MaterialUtils.hpp"

#include <isaacsim/client/prims/materials/visual_materials/OmniGlassMaterial.hpp>
#include <isaacsim/client/prims/materials/visual_materials/VisualMaterial.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <memory>
#include <string>
#include <utility>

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

namespace
{

constexpr const char* g_kSourceAsset = "OmniGlass.mdl";
constexpr const char* g_kSubIdentifier = "OmniGlass";

const ShaderInputSpecifications g_kInputs{
    { "glass_color", { "float3", std::make_pair(0.0, 1.0) } },
    { "glass_color_texture", { "asset" } },
    { "depth", { "float", std::make_pair(0.0, 1000.0) } },
    { "frosting_roughness", { "float", std::make_pair(0.0, 1.0) } },
    { "roughness_texture_influence", { "float", std::make_pair(0.0, 1.0) } },
    { "roughness_texture", { "asset" } },
    { "glass_ior", { "float" } },
    { "thin_walled", { "bool" } },
    { "reflection_color_texture", { "asset" } },
    { "reflection_color", { "float3", std::make_pair(0.0, 1.0) } },
    { "normal_map_texture", { "asset" } },
    { "normal_map_strength", { "float" } },
    { "geometry_normal_roughness_strength", { "float", std::make_pair(0.0, 1.0) } },
    { "flip_tangent_u", { "bool" } },
    { "flip_tangent_v", { "bool" } },
    { "enable_opacity", { "bool" } },
    { "cutout_opacity", { "float", std::make_pair(0.0, 1.0) } },
    { "cutout_opacity_texture", { "asset" } },
    { "cutout_opacity_mono_source", { "int" } },
    { "opacity_threshold", { "float", std::make_pair(0.0, 1.0) } },
    { "project_uvw", { "bool" } },
    { "world_or_object", { "bool" } },
    { "uv_space_index", { "int", std::make_pair(0.0, 3.0) } },
    { "texture_translate", { "float2" } },
    { "texture_rotate", { "float" } },
    { "texture_scale", { "float2" } },
};

bool isShaderOfType(const std::shared_ptr<interfaces::IContext>& context, const std::string& shaderPath)
{
    return details::isMdlShader(context, shaderPath, g_kSourceAsset);
}

} // namespace

OmniGlassMaterial::OmniGlassMaterial(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : VisualMaterial(std::move(context), paths, g_kInputs, isShaderOfType, "OmniGlass")
{
}

OmniGlassMaterial OmniGlassMaterial::define(const std::shared_ptr<interfaces::IContext>& context,
                                            const interfaces::Paths& paths)
{
    return OmniGlassMaterial(context, _defineMdlMaterials(context, paths, g_kSourceAsset, g_kSubIdentifier));
}

array::Array OmniGlassMaterial::areOfType(const std::shared_ptr<interfaces::IContext>& context,
                                          const interfaces::Paths& paths)
{
    return _areOfType(context, paths, isShaderOfType);
}

} // namespace visual_materials
} // namespace materials
} // namespace prims
} // namespace client
} // namespace isaacsim
