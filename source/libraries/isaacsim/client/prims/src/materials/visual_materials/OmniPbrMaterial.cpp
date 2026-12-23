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

#include <isaacsim/client/prims/materials/visual_materials/OmniPbrMaterial.hpp>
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

constexpr const char* g_kSourceAsset = "OmniPBR.mdl";
constexpr const char* g_kSubIdentifier = "OmniPBR";

const ShaderInputSpecifications g_kInputs{
    { "diffuse_color_constant", { "float3", std::make_pair(0.0, 1.0) } },
    { "diffuse_texture", { "asset" } },
    { "albedo_desaturation", { "float" } },
    { "albedo_add", { "float" } },
    { "albedo_brightness", { "float" } },
    { "diffuse_tint", { "float3", std::make_pair(0.0, 1.0) } },
    { "reflection_roughness_constant", { "float", std::make_pair(0.0, 1.0) } },
    { "reflection_roughness_texture_influence", { "float", std::make_pair(0.0, 1.0) } },
    { "reflectionroughness_texture", { "asset" } },
    { "metallic_constant", { "float", std::make_pair(0.0, 1.0) } },
    { "metallic_texture_influence", { "float", std::make_pair(0.0, 1.0) } },
    { "metallic_texture", { "asset" } },
    { "specular_level", { "float" } },
    { "enable_ORM_texture", { "bool" } },
    { "ORM_texture", { "asset" } },
    { "ao_to_diffuse", { "float", std::make_pair(0.0, 1.0) } },
    { "ao_texture", { "asset" } },
    { "enable_emission", { "bool" } },
    { "emissive_color", { "float3", std::make_pair(0.0, 1.0) } },
    { "emissive_color_texture", { "asset" } },
    { "emissive_mask_texture", { "asset" } },
    { "emissive_intensity", { "float" } },
    { "enable_opacity", { "bool" } },
    { "opacity_texture", { "asset" } },
    { "opacity_constant", { "float", std::make_pair(0.0, 1.0) } },
    { "enable_opacity_texture", { "bool" } },
    { "opacity_mode", { "int" } },
    { "opacity_threshold", { "float", std::make_pair(0.0, 1.0) } },
    { "geometry_normal_roughness_strength", { "float", std::make_pair(0.0, 1.0) } },
    { "bump_factor", { "float" } },
    { "normalmap_texture", { "asset" } },
    { "detail_bump_factor", { "float" } },
    { "detail_normalmap_texture", { "asset" } },
    { "flip_tangent_u", { "bool" } },
    { "flip_tangent_v", { "bool" } },
    { "project_uvw", { "bool" } },
    { "world_or_object", { "bool" } },
    { "uv_space_index", { "int", std::make_pair(0.0, 3.0) } },
    { "texture_translate", { "float2" } },
    { "texture_rotate", { "float" } },
    { "texture_scale", { "float2" } },
    { "detail_texture_translate", { "float2" } },
    { "detail_texture_rotate", { "float" } },
    { "detail_texture_scale", { "float2" } },
    { "round_edges_radius", { "float" } },
    { "round_edges_roundness", { "float", std::make_pair(0.0, 1.0) } },
    { "round_edges_across_materials", { "bool" } },
};

bool isShaderOfType(const std::shared_ptr<interfaces::IContext>& context, const std::string& shaderPath)
{
    return details::isMdlShader(context, shaderPath, g_kSourceAsset);
}

} // namespace

OmniPbrMaterial::OmniPbrMaterial(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : VisualMaterial(std::move(context), paths, g_kInputs, isShaderOfType, "OmniPBR")
{
}

OmniPbrMaterial OmniPbrMaterial::define(const std::shared_ptr<interfaces::IContext>& context,
                                        const interfaces::Paths& paths)
{
    return OmniPbrMaterial(context, _defineMdlMaterials(context, paths, g_kSourceAsset, g_kSubIdentifier));
}

array::Array OmniPbrMaterial::areOfType(const std::shared_ptr<interfaces::IContext>& context,
                                        const interfaces::Paths& paths)
{
    return _areOfType(context, paths, isShaderOfType);
}

} // namespace visual_materials
} // namespace materials
} // namespace prims
} // namespace client
} // namespace isaacsim
