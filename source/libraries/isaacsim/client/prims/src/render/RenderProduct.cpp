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

#include "../details/Arguments.hpp"

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/render/RenderProduct.hpp>
#include <isaacsim/client/prims/render/RenderVar.hpp>
#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/client/utils/Prim.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace render
{
namespace
{
/** @brief The API schema of the attributes that route a RenderProduct to a sensor participant. */
constexpr char g_kPublicationApi[] = "IsaacSensorPublicationAPI";
} // namespace

RenderProduct::RenderProduct(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : Prim(std::move(context), paths, /*resolvePaths=*/true, "RenderProduct")
{
}

RenderProduct RenderProduct::define(
    const std::shared_ptr<interfaces::IContext>& context,
    const interfaces::Paths& paths,
    const std::optional<std::variant<std::vector<std::string>, std::vector<std::vector<std::string>>>>& sourceNames,
    const std::optional<std::vector<std::string>>& appliedSchemas)
{
    const std::vector<std::string> productPaths = prims::details::toStringList(paths);
    const auto* shared = sourceNames ? std::get_if<std::vector<std::string>>(&*sourceNames) : nullptr;
    const auto sources = !sourceNames ? std::vector<std::vector<std::string>>{} :
                         shared       ? std::vector<std::vector<std::string>>{ *shared } :
                                        std::get<std::vector<std::vector<std::string>>>(*sourceNames);
    if (!sources.empty() && sources.size() != 1 && sources.size() != productPaths.size())
    {
        throw std::invalid_argument("Expected 1 or " + std::to_string(productPaths.size()) +
                                    " source name lists in 'source_names', one per RenderProduct, got " +
                                    std::to_string(sources.size()));
    }
    std::vector<std::vector<std::string>> targets(productPaths.size());
    std::vector<std::string> variablePaths;
    std::vector<std::string> variableSources;
    for (size_t i = 0; i < productPaths.size() && !sources.empty(); ++i)
    {
        std::unordered_set<std::string> seen;
        for (const auto& name : sources[sources.size() == 1 ? 0 : i])
        {
            if (name.find('/') != std::string::npos || !utils::isValidPrimPath("/" + name) || !seen.insert(name).second)
            {
                throw std::invalid_argument("Invalid RenderVar source name '" + name + "' for the RenderProduct at '" +
                                            productPaths[i] + "': source names must be unique valid child prim names");
            }
            const auto path = productPaths[i] + "/" + name;
            targets[i].push_back(path);
            variablePaths.push_back(path);
            variableSources.push_back(name);
        }
    }
    if (!variablePaths.empty())
    {
        const std::unordered_set<std::string> uniqueProducts(productPaths.begin(), productPaths.end());
        if (uniqueProducts.size() != productPaths.size())
        {
            throw std::invalid_argument("RenderProduct paths must be unique when creating child RenderVars");
        }
        const std::unordered_set<std::string> children(variablePaths.begin(), variablePaths.end());
        for (const auto& path : productPaths)
        {
            for (auto end = path.size(); end != std::string::npos && end > 0; end = path.rfind('/', end - 1))
            {
                if (children.count(path.substr(0, end)))
                {
                    throw std::invalid_argument("The RenderProduct path '" + path +
                                                "' cannot be a child RenderVar or its descendant");
                }
            }
        }
    }
    auto products = RenderProduct(context, _definePrims(context, productPaths, "RenderProduct"));
    try
    {
        for (const auto& schema : appliedSchemas.value_or(std::vector<std::string>{ g_kPublicationApi }))
        {
            const auto separator = schema.find(':');
            const auto instance = separator == std::string::npos ?
                                      std::optional<std::string>{} :
                                      std::optional<std::string>{ schema.substr(separator + 1) };
            if (!array::all(products.applyApi(schema.substr(0, separator), instance)).item<bool>())
            {
                throw std::runtime_error("Cannot apply the schema '" + schema + "' to the RenderProducts");
            }
        }
        if (!variablePaths.empty())
        {
            RenderVar::define(context, variablePaths, variableSources);
            products.setOrderedVarPaths(targets);
        }
    }
    catch (...)
    {
        // Best effort: the original failure is the one reported. Removing a product removes its child RenderVars.
        (void)utils::getPrimInterface(context).removePrim(products.paths());
        throw;
    }
    return products;
}

array::Array RenderProduct::areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    return Prim(context, paths).isA("RenderProduct");
}

void RenderProduct::setProductNames(const std::variant<std::string, std::vector<std::string>>& productNames,
                                    const std::optional<array::Array>& indices) const
{
    const auto values = _resolveStringList(productNames, indices, "product_names");
    createAttribute("productName", "token", indices);
    setAttributeValues("productName", values, indices);
}

std::vector<std::string> RenderProduct::getProductNames(const std::optional<array::Array>& indices) const
{
    return std::get<std::vector<std::string>>(getAttributeValues("productName", indices));
}

void RenderProduct::setProductTypes(const std::variant<std::string, std::vector<std::string>>& productTypes,
                                    const std::optional<array::Array>& indices) const
{
    const auto values = _resolveStringList(productTypes, indices, "product_types");
    createAttribute("productType", "token", indices);
    setAttributeValues("productType", values, indices);
}

std::vector<std::string> RenderProduct::getProductTypes(const std::optional<array::Array>& indices) const
{
    return std::get<std::vector<std::string>>(getAttributeValues("productType", indices));
}

void RenderProduct::setResolutions(const array::Array& resolutions, const std::optional<array::Array>& indices) const
{
    for (double value : resolutions.flatten().get<std::vector<double>>())
    {
        if (!std::isfinite(value) || value <= 0 || value > std::numeric_limits<int32_t>::max() ||
            std::floor(value) != value)
        {
            throw std::invalid_argument("Invalid component " + std::to_string(value) +
                                        " in 'resolutions': expected positive 32-bit integers in (width, height) "
                                        "order");
        }
    }
    createAttribute("resolution", "int2", indices);
    setAttributeValues("resolution", resolutions.toDtype(array::Dtype::Int32()), indices);
}

array::Array RenderProduct::getResolutions(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(getAttributeValues("resolution", indices));
}

void RenderProduct::setPixelAspectRatios(const array::Array& pixelAspectRatios,
                                         const std::optional<array::Array>& indices) const
{
    const auto rows = pixelAspectRatios.toDtype(array::Dtype::Float32());
    for (float value : rows.flatten().get<std::vector<float>>())
    {
        if (!std::isfinite(value) || value <= 0)
        {
            throw std::invalid_argument("Invalid ratio " + std::to_string(value) +
                                        " in 'pixel_aspect_ratios': expected finite positive floats");
        }
    }
    createAttribute("pixelAspectRatio", "float", indices);
    setAttributeValues("pixelAspectRatio", rows, indices);
}

array::Array RenderProduct::getPixelAspectRatios(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(getAttributeValues("pixelAspectRatio", indices));
}

void RenderProduct::setAspectRatioConformPolicies(const std::variant<std::string, std::vector<std::string>>& policies,
                                                  const std::optional<array::Array>& indices) const
{
    const auto values = _resolveStringList(policies, indices, "policies");
    createAttribute("aspectRatioConformPolicy", "token", indices);
    setAttributeValues("aspectRatioConformPolicy", values, indices);
}

std::vector<std::string> RenderProduct::getAspectRatioConformPolicies(const std::optional<array::Array>& indices) const
{
    return std::get<std::vector<std::string>>(getAttributeValues("aspectRatioConformPolicy", indices));
}

void RenderProduct::setDataWindowsNdc(const array::Array& dataWindows, const std::optional<array::Array>& indices) const
{
    const auto rows = dataWindows.broadcastTo({ _resolveIndexedSize(indices), 4 });
    createAttribute("dataWindowNDC", "float4", indices);
    setAttributeValues("dataWindowNDC", rows.toDtype(array::Dtype::Float32()), indices);
}

array::Array RenderProduct::getDataWindowsNdc(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(getAttributeValues("dataWindowNDC", indices));
}

void RenderProduct::setDisabledDepthOfField(const array::Array& disabled, const std::optional<array::Array>& indices) const
{
    const auto rows = disabled.broadcastTo({ _resolveIndexedSize(indices), 1 });
    createAttribute("disableDepthOfField", "bool", indices);
    setAttributeValues("disableDepthOfField", rows.toDtype(array::Dtype::Bool()), indices);
}

array::Array RenderProduct::getDisabledDepthOfField(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(getAttributeValues("disableDepthOfField", indices));
}

void RenderProduct::setDisabledMotionBlur(const array::Array& disabled, const std::optional<array::Array>& indices) const
{
    const auto rows = disabled.broadcastTo({ _resolveIndexedSize(indices), 1 });
    createAttribute("disableMotionBlur", "bool", indices);
    setAttributeValues("disableMotionBlur", rows.toDtype(array::Dtype::Bool()), indices);
}

array::Array RenderProduct::getDisabledMotionBlur(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(getAttributeValues("disableMotionBlur", indices));
}

void RenderProduct::setCameraPaths(const std::variant<std::string, std::vector<std::string>>& cameraPaths,
                                   const std::optional<array::Array>& indices) const
{
    std::vector<std::vector<std::string>> targets;
    for (const auto& path : _resolveStringList(cameraPaths, indices, "camera_paths"))
    {
        targets.push_back(path.empty() ? std::vector<std::string>{} : std::vector<std::string>{ path });
    }
    setRelationshipTargets("camera", targets, indices);
}

std::vector<std::string> RenderProduct::getCameraPaths(const std::optional<array::Array>& indices) const
{
    const auto productPaths = _resolveIndexedPaths(indices);
    const auto targetLists = getRelationshipTargets("camera", indices);
    std::vector<std::string> paths;
    paths.reserve(targetLists.size());
    for (size_t i = 0; i < targetLists.size(); ++i)
    {
        if (targetLists[i].size() > 1)
        {
            throw std::runtime_error("The camera relationship of the RenderProduct at '" + productPaths[i] + "' has " +
                                     std::to_string(targetLists[i].size()) + " targets, expected at most one");
        }
        paths.push_back(targetLists[i].empty() ? std::string{} : targetLists[i].front());
    }
    return paths;
}

void RenderProduct::setOrderedVarPaths(const std::vector<std::vector<std::string>>& varPaths,
                                       const std::optional<array::Array>& indices) const
{
    setRelationshipTargets("orderedVars", varPaths, indices);
}

std::vector<std::vector<std::string>> RenderProduct::getOrderedVarPaths(const std::optional<array::Array>& indices) const
{
    return getRelationshipTargets("orderedVars", indices);
}

void RenderProduct::setPublication(const std::optional<std::string>& provider,
                                   std::optional<uint32_t> host,
                                   std::optional<bool> enabled,
                                   const std::optional<array::Array>& indices) const
{
    const auto selected = _resolveIndexValues(indices);
    if ((!provider && !host && !enabled) || selected.empty())
    {
        return;
    }
    if (!array::all(applyApi(g_kPublicationApi, std::nullopt, indices)).item<bool>())
    {
        std::string paths;
        for (const auto& path : _resolveIndexedPaths(indices))
        {
            paths += (paths.empty() ? "" : ", ") + path;
        }
        throw std::runtime_error(std::string("Cannot apply ") + g_kPublicationApi + " to the RenderProducts " + paths);
    }
    const auto count = static_cast<int64_t>(selected.size());
    if (provider)
    {
        createAttribute("isaac:sensor:provider", "token", indices);
        setAttributeValues("isaac:sensor:provider", std::vector<std::string>(selected.size(), *provider), indices);
    }
    if (host)
    {
        createAttribute("isaac:sensor:host", "uint", indices);
        setAttributeValues("isaac:sensor:host",
                           array::Array(std::vector<uint32_t>(selected.size(), *host)).reshape({ count, 1 }), indices);
    }
    if (enabled)
    {
        createAttribute("isaac:sensor:enabled", "bool", indices);
        setAttributeValues("isaac:sensor:enabled",
                           array::Array(std::vector<bool>(selected.size(), *enabled)).reshape({ count, 1 }), indices);
    }
}

} // namespace render
} // namespace prims
} // namespace client
} // namespace isaacsim
