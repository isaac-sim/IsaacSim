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
#include <isaacsim/client/prims/materials/visual_materials/VisualMaterial.hpp>
#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IPrim.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/logging/Logging.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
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
namespace visual_materials
{

namespace
{

const isaacsim::common::logging::Logger g_kLogger("isaacsim.client.prims");

bool isShader(const std::shared_ptr<interfaces::IContext>& context, const std::string& path)
{
    // A connection may target a prim that does not exist, which is not a shader either.
    const auto flags = utils::getPrimInterface(context).isA(path, "Shader");
    return flags.hasValue() && flags.getValue().front();
}

array::Dtype getDtype(const std::string& typeName)
{
    if (typeName == "bool")
    {
        return array::Dtype::Bool();
    }
    if (typeName == "int")
    {
        return array::Dtype::Int32();
    }
    return array::Dtype::Float32();
}

template <typename T>
array::Array clipValues(const array::Array& rows, const std::pair<double, double>& range, const std::string& name)
{
    std::vector<T> values = rows.flatten().get<std::vector<T>>();
    const T minimum = static_cast<T>(range.first);
    const T maximum = static_cast<T>(range.second);
    bool clipped = false;
    for (T& value : values)
    {
        if (value < minimum || value > maximum)
        {
            value = std::clamp(value, minimum, maximum);
            clipped = true;
        }
    }
    if (clipped)
    {
        ISAACSIM_LOG_WARN(g_kLogger,
                          "Input values for '{}' are out of range. Values will be clipped to the range [{}, {}]", name,
                          range.first, range.second);
    }
    return array::Array(values).reshape(rows.shape());
}

const ShaderInputSpecification& getInputSpecification(const ShaderInputSpecifications& inputs, const std::string& name)
{
    const auto found = inputs.find(name);
    if (found == inputs.end())
    {
        std::string names;
        for (const auto& [inputName, specification] : inputs)
        {
            names += (names.empty() ? "'" : ", '") + inputName + "'";
        }
        throw std::invalid_argument("Invalid input name: '" + name + "'. Supported inputs: " + names);
    }
    return found->second;
}

} // namespace

VisualMaterial::VisualMaterial(std::shared_ptr<interfaces::IContext> context,
                               const interfaces::Paths& paths,
                               const ShaderInputSpecifications& inputs,
                               const ShaderPredicate& isShaderOfType,
                               const std::string& typeDescription)
    : Prim(std::move(context), paths, /*resolvePaths=*/true, "Material"), m_inputs(&inputs)
{
    const std::vector<std::string> shaderPaths = _findShaders(m_context, m_paths);
    for (std::size_t i = 0; i < m_paths.size(); ++i)
    {
        if (shaderPaths[i].empty())
        {
            throw std::runtime_error("The wrapped prim at path '" + m_paths[i] + "' has no surface shader");
        }
        if (!isShaderOfType(m_context, shaderPaths[i]))
        {
            throw std::runtime_error("The wrapped prim at path '" + m_paths[i] + "' is not a material of type '" +
                                     typeDescription + "' (shader: '" + shaderPaths[i] + "')");
        }
    }
    m_shaders.emplace(m_context, shaderPaths, /*resolvePaths=*/false);
}

const isaacsim::client::prims::Prim& VisualMaterial::getShaders() const
{
    return *m_shaders;
}

void VisualMaterial::setInputValues(const std::string& name,
                                    const ShaderInputValueType& values,
                                    const std::optional<array::Array>& indices) const
{
    const ShaderInputSpecification& specification = getInputSpecification(*m_inputs, name);
    const std::string attribute = "inputs:" + name;
    const bool isAsset = specification.typeName == "asset";
    if (isAsset == std::holds_alternative<array::Array>(values))
    {
        throw std::invalid_argument("Invalid values for input '" + name + "': expected " +
                                    (isAsset ? "asset paths (strings)" : "numeric values"));
    }
    // Resolve the values before modifying any prim; the context checks their count when writing.
    prims::InputValueType resolvedValues;
    if (isAsset)
    {
        resolvedValues = std::holds_alternative<std::string>(values) ?
                             prims::InputValueType(std::get<std::string>(values)) :
                             prims::InputValueType(std::get<std::vector<std::string>>(values));
    }
    else
    {
        const array::Dtype dtype = getDtype(specification.typeName);
        array::Array rows = std::get<array::Array>(values).toDevice(array::Device::Cpu()).toDtype(dtype);
        if (specification.range.has_value())
        {
            rows = dtype == array::Dtype::Int32() ? clipValues<int32_t>(rows, *specification.range, name) :
                                                    clipValues<float>(rows, *specification.range, name);
        }
        resolvedValues = rows;
    }
    std::vector<std::string> shaderPaths;
    for (const int64_t index : _resolveIndexValues(indices))
    {
        shaderPaths.push_back(m_shaders->paths()[index]);
    }
    details::ensureAttribute(m_context, shaderPaths, attribute, specification.typeName);
    m_shaders->setAttributeValues(attribute, resolvedValues, indices);
}

isaacsim::client::prims::OutputValueType VisualMaterial::getInputValues(const std::string& name,
                                                                        const std::optional<array::Array>& indices) const
{
    getInputSpecification(*m_inputs, name);
    return m_shaders->getAttributeValues("inputs:" + name, indices);
}

array::Array VisualMaterial::areOfType(const std::shared_ptr<interfaces::IContext>& context,
                                       const interfaces::Paths& paths)
{
    return _areOfType(context, paths, [](const auto& /*context*/, const auto& /*shaderPath*/) { return true; });
}

array::Array VisualMaterial::_areOfType(const std::shared_ptr<interfaces::IContext>& context,
                                        const interfaces::Paths& paths,
                                        const ShaderPredicate& isShaderOfType)
{
    const Prim prims(context, paths);
    const std::vector<std::string> shaderPaths = _findShaders(context, prims.paths());
    std::vector<bool> haveShaderOfType(shaderPaths.size());
    for (std::size_t i = 0; i < shaderPaths.size(); ++i)
    {
        haveShaderOfType[i] = !shaderPaths[i].empty() && isShaderOfType(context, shaderPaths[i]);
    }
    return prims.isA("Material") && array::Array(haveShaderOfType).reshape({ -1, 1 });
}

std::vector<std::string> VisualMaterial::_findShaders(const std::shared_ptr<interfaces::IContext>& context,
                                                      const std::vector<std::string>& paths)
{
    std::vector<std::string> shaderPaths(paths.size());
    // Follow the surface output connections, preferring the MDL render context.
    interfaces::IPrim& primInterface = utils::getPrimInterface(context);
    for (const char* output : { "outputs:mdl:surface", "outputs:surface" })
    {
        auto connections = primInterface.getPrimAttributeConnections(paths, output);
        if (!connections.hasValue() && connections.getError().code == interfaces::StatusCode::eNotSupported)
        {
            // The context cannot read connections: only the child shader prims can be found.
            break;
        }
        const std::vector<interfaces::AttributeConnections> sources = utils::take(std::move(connections));
        for (std::size_t i = 0; i < paths.size(); ++i)
        {
            for (const std::string& source : sources[i])
            {
                const std::string sourcePrim = source.substr(0, source.rfind('.'));
                if (shaderPaths[i].empty() && isShader(context, sourcePrim))
                {
                    shaderPaths[i] = sourcePrim;
                }
            }
        }
    }
    // Otherwise, look for a child shader prim with a conventional name.
    const std::vector<std::vector<std::string>> children = utils::readChildren(context, paths);
    for (std::size_t i = 0; i < paths.size(); ++i)
    {
        for (const char* name : { "/Shader", "/shader" })
        {
            const std::string childPath = paths[i] + name;
            if (shaderPaths[i].empty() &&
                std::find(children[i].begin(), children[i].end(), childPath) != children[i].end() &&
                isShader(context, childPath))
            {
                shaderPaths[i] = childPath;
            }
        }
    }
    return shaderPaths;
}

std::vector<std::string> VisualMaterial::_defineMdlMaterials(const std::shared_ptr<interfaces::IContext>& context,
                                                             const interfaces::Paths& paths,
                                                             const std::string& sourceAsset,
                                                             const std::string& subIdentifier)
{
    std::vector<std::string> materialPaths = _definePrims(context, paths, "Material");
    std::vector<std::string> shaderPaths;
    std::vector<interfaces::AttributeConnections> sources;
    for (const std::string& path : materialPaths)
    {
        shaderPaths.push_back(path + "/Shader");
        sources.push_back({ shaderPaths.back() + ".outputs:out" });
    }
    details::removeOnFailure(
        context, materialPaths,
        [&]()
        {
            interfaces::IPrim& primInterface = utils::getPrimInterface(context);
            utils::take(primInterface.definePrim(shaderPaths, "Shader"));
            const Prim materials(context, materialPaths, /*resolvePaths=*/false);
            for (const char* output : { "outputs:mdl:surface", "outputs:mdl:volume", "outputs:mdl:displacement" })
            {
                materials.createAttribute(output, "token");
                utils::take(primInterface.setPrimAttributeConnections(materialPaths, output, sources));
            }
            const Prim shaders(context, shaderPaths, /*resolvePaths=*/false);
            const std::size_t count = shaderPaths.size();
            shaders.createAttribute("outputs:out", "token");
            shaders.setAttributeValues("info:implementationSource", std::vector<std::string>(count, "sourceAsset"));
            shaders.createAttribute("info:mdl:sourceAsset", "asset");
            shaders.setAttributeValues("info:mdl:sourceAsset", std::vector<std::string>(count, sourceAsset));
            shaders.createAttribute("info:mdl:sourceAsset:subIdentifier", "token");
            shaders.setAttributeValues(
                "info:mdl:sourceAsset:subIdentifier", std::vector<std::string>(count, subIdentifier));
        });
    return materialPaths;
}

} // namespace visual_materials
} // namespace materials
} // namespace prims
} // namespace client
} // namespace isaacsim
