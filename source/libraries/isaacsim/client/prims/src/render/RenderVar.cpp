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
#include <isaacsim/client/prims/render/RenderVar.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <cstddef>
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
namespace render
{

RenderVar::RenderVar(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : Prim(std::move(context), paths, /*resolvePaths=*/true, "RenderVar")
{
}

RenderVar RenderVar::define(const std::shared_ptr<interfaces::IContext>& context,
                            const interfaces::Paths& paths,
                            const std::optional<std::variant<std::string, std::vector<std::string>>>& sourceNames)
{
    // Validate the source name count before defining any prim.
    if (sourceNames && std::holds_alternative<std::vector<std::string>>(*sourceNames))
    {
        const std::size_t count = prims::details::toStringList(paths).size();
        const auto& names = std::get<std::vector<std::string>>(*sourceNames);
        if (names.empty() || (names.size() != 1 && names.size() != count))
        {
            throw std::invalid_argument("Expected 1 or " + std::to_string(count) +
                                        " source names in 'source_names', one per RenderVar, got " +
                                        std::to_string(names.size()));
        }
    }
    auto variables = RenderVar(context, _definePrims(context, paths, "RenderVar"));
    if (sourceNames)
    {
        variables.setSourceNames(*sourceNames);
    }
    return variables;
}

array::Array RenderVar::areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    return Prim(context, paths).isA("RenderVar");
}

void RenderVar::setDataTypes(const std::variant<std::string, std::vector<std::string>>& dataTypes,
                             const std::optional<array::Array>& indices) const
{
    const auto values = _resolveStringList(dataTypes, indices, "data_types");
    createAttribute("dataType", "token", indices);
    setAttributeValues("dataType", values, indices);
}

std::vector<std::string> RenderVar::getDataTypes(const std::optional<array::Array>& indices) const
{
    return std::get<std::vector<std::string>>(getAttributeValues("dataType", indices));
}

void RenderVar::setSourceNames(const std::variant<std::string, std::vector<std::string>>& sourceNames,
                               const std::optional<array::Array>& indices) const
{
    const auto values = _resolveStringList(sourceNames, indices, "source_names");
    createAttribute("sourceName", "string", indices);
    setAttributeValues("sourceName", values, indices);
}

std::vector<std::string> RenderVar::getSourceNames(const std::optional<array::Array>& indices) const
{
    return std::get<std::vector<std::string>>(getAttributeValues("sourceName", indices));
}

void RenderVar::setSourceTypes(const std::variant<std::string, std::vector<std::string>>& sourceTypes,
                               const std::optional<array::Array>& indices) const
{
    const auto values = _resolveStringList(sourceTypes, indices, "source_types");
    createAttribute("sourceType", "token", indices);
    setAttributeValues("sourceType", values, indices);
}

std::vector<std::string> RenderVar::getSourceTypes(const std::optional<array::Array>& indices) const
{
    return std::get<std::vector<std::string>>(getAttributeValues("sourceType", indices));
}

} // namespace render
} // namespace prims
} // namespace client
} // namespace isaacsim
