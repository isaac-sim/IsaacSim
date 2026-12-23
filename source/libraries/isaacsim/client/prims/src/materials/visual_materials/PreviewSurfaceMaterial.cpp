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

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/materials/visual_materials/PreviewSurfaceMaterial.hpp>
#include <isaacsim/client/prims/materials/visual_materials/VisualMaterial.hpp>
#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IPrim.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <memory>
#include <string>
#include <utility>
#include <vector>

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

constexpr const char* g_kShaderId = "UsdPreviewSurface";

const ShaderInputSpecifications g_kInputs{
    { "diffuseColor", { "float3", std::make_pair(0.0, 1.0) } },
    { "emissiveColor", { "float3", std::make_pair(0.0, 1.0) } },
    { "specularColor", { "float3", std::make_pair(0.0, 1.0) } },
    { "useSpecularWorkflow", { "int", std::make_pair(0.0, 1.0) } },
    { "metallic", { "float", std::make_pair(0.0, 1.0) } },
    { "roughness", { "float", std::make_pair(0.0, 1.0) } },
    { "clearcoat", { "float", std::make_pair(0.0, 1.0) } },
    { "clearcoatRoughness", { "float", std::make_pair(0.0, 1.0) } },
    { "opacity", { "float", std::make_pair(0.0, 1.0) } },
    { "opacityThreshold", { "float", std::make_pair(0.0, 1.0) } },
    { "ior", { "float" } },
    { "normal", { "float3", std::make_pair(-1.0, 1.0) } },
    { "displacement", { "float" } },
};

bool isShaderOfType(const std::shared_ptr<interfaces::IContext>& context, const std::string& shaderPath)
{
    return details::readString(context, shaderPath, "info:id") == g_kShaderId;
}

} // namespace

PreviewSurfaceMaterial::PreviewSurfaceMaterial(std::shared_ptr<interfaces::IContext> context,
                                               const interfaces::Paths& paths)
    : VisualMaterial(std::move(context), paths, g_kInputs, isShaderOfType, "USD Preview Surface")
{
}

PreviewSurfaceMaterial PreviewSurfaceMaterial::define(const std::shared_ptr<interfaces::IContext>& context,
                                                      const interfaces::Paths& paths)
{
    const std::vector<std::string> materialPaths = _definePrims(context, paths, "Material");
    std::vector<std::string> shaderPaths;
    for (const std::string& path : materialPaths)
    {
        shaderPaths.push_back(path + "/Shader");
    }
    details::removeOnFailure(
        context, materialPaths,
        [&]()
        {
            interfaces::IPrim& primInterface = utils::getPrimInterface(context);
            utils::take(primInterface.definePrim(shaderPaths, "Shader"));
            const Prim shaders(context, shaderPaths, /*resolvePaths=*/false);
            shaders.setAttributeValues("info:id", std::vector<std::string>(shaderPaths.size(), g_kShaderId));
            for (const char* output : { "outputs:surface", "outputs:displacement" })
            {
                shaders.createAttribute(output, "token");
                std::vector<interfaces::AttributeConnections> sources;
                for (const std::string& shaderPath : shaderPaths)
                {
                    sources.push_back({ shaderPath + "." + output });
                }
                utils::take(primInterface.setPrimAttributeConnections(materialPaths, output, sources));
            }
        });
    return PreviewSurfaceMaterial(context, materialPaths);
}

array::Array PreviewSurfaceMaterial::areOfType(const std::shared_ptr<interfaces::IContext>& context,
                                               const interfaces::Paths& paths)
{
    return _areOfType(context, paths, isShaderOfType);
}

} // namespace visual_materials
} // namespace materials
} // namespace prims
} // namespace client
} // namespace isaacsim
