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
#include <isaacsim/client/utils/Context.hpp>

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace materials
{
namespace details
{

namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;

/** @brief Throws if a prim is not of the expected type. */
inline void requireTypes(const std::vector<std::string>& paths,
                         const std::vector<bool>& areOfType,
                         const std::string& typeDescription)
{
    for (std::size_t i = 0; i < paths.size(); ++i)
    {
        if (!areOfType[i])
        {
            throw std::runtime_error("The wrapped prim at path '" + paths[i] + "' is not a " + typeDescription);
        }
    }
}

/**
 * @brief Reads a string-valued attribute (e.g. a token or an asset path) of one prim.
 * @return The value, or no value if the attribute is missing or does not hold a string.
 */
inline std::optional<std::string> readString(const std::shared_ptr<interfaces::IContext>& context,
                                             const std::string& path,
                                             const std::string& attribute)
{
    auto values = utils::getDataInterface(context).read(path, attribute);
    if (!values.hasValue())
    {
        return std::nullopt;
    }
    const auto& storage = values.getValue().getStorage();
    if (const auto* strings = std::get_if<interfaces::Values::StringList>(&storage); strings && strings->size() == 1)
    {
        return strings->front();
    }
    if (const auto* string = std::get_if<std::string>(&storage))
    {
        return *string;
    }
    return std::nullopt;
}

/**
 * @brief Creates an attribute on the prims that do not have it yet, leaving the existing ones untouched.
 * @details An existing attribute is kept even if it has another type, since assets may author inputs with an
 *          equivalent type (e.g. @c color3f instead of @c float3).
 */
inline void ensureAttribute(const std::shared_ptr<interfaces::IContext>& context,
                            const std::vector<std::string>& paths,
                            const std::string& attribute,
                            const std::string& typeName)
{
    if (paths.empty())
    {
        return;
    }
    const interfaces::IData& data = utils::getDataInterface(context);
    if (data.read(paths, attribute).hasValue())
    {
        return;
    }
    std::vector<std::string> missing;
    for (const std::string& path : paths)
    {
        if (!data.read(path, attribute).hasValue())
        {
            missing.push_back(path);
        }
    }
    if (!missing.empty())
    {
        utils::take(utils::getPrimInterface(context).createPrimAttribute(missing, attribute, typeName));
    }
}

/**
 * @brief Runs an authoring step on newly defined prims, removing the prims if the step fails.
 * @details A failed @c define then leaves the stage as it was, so that it can be retried.
 */
template <typename Function>
void removeOnFailure(const std::shared_ptr<interfaces::IContext>& context,
                     const std::vector<std::string>& definedPaths,
                     Function&& author)
{
    try
    {
        author();
    }
    catch (...)
    {
        // Best effort: the original failure is the one reported.
        (void)utils::getPrimInterface(context).removePrim(definedPaths);
        throw;
    }
}

/**
 * @brief Checks whether the shader prim at a path is an MDL shader of the given module.
 * @param[in] context     Simulation context of the shader.
 * @param[in] shaderPath  Path of an existing shader prim.
 * @param[in] sourceAsset MDL module file name (e.g. @c "OmniPBR.mdl"), compared case-insensitively against the file
 *                        name of the shader's MDL source asset path.
 */
inline bool isMdlShader(const std::shared_ptr<interfaces::IContext>& context,
                        const std::string& shaderPath,
                        const std::string& sourceAsset)
{
    const auto toLower = [](std::string value)
    {
        std::transform(value.begin(), value.end(), value.begin(),
                       [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
        return value;
    };
    const std::optional<std::string> asset = readString(context, shaderPath, "info:mdl:sourceAsset");
    if (!asset.has_value())
    {
        return false;
    }
    const std::string assetPath = toLower(*asset);
    return assetPath.substr(assetPath.find_last_of("/\\") + 1) == toLower(sourceAsset);
}

} // namespace details
} // namespace materials
} // namespace prims
} // namespace client
} // namespace isaacsim
