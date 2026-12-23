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

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/lights/Light.hpp>
#include <isaacsim/client/prims/lights/RectLight.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <memory>
#include <optional>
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
namespace lights
{

RectLight::RectLight(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : Light(std::move(context), paths, /*typeName=*/"RectLight")
{
}

RectLight RectLight::define(const std::shared_ptr<interfaces::IContext>& context,
                            const interfaces::Paths& paths,
                            const std::optional<array::Array>& widths,
                            const std::optional<array::Array>& heights,
                            const std::optional<std::variant<std::string, std::vector<std::string>>>& textureFiles,
                            const std::optional<array::Array>& intensities,
                            const std::optional<ColorType>& colors)
{
    RectLight rectLights(context, _definePrims(context, paths, "RectLight"));
    rectLights.resetXformOpProperties();
    if (widths.has_value())
    {
        rectLights.setWidths(*widths);
    }
    if (heights.has_value())
    {
        rectLights.setHeights(*heights);
    }
    if (textureFiles.has_value())
    {
        rectLights.setTextureFiles(*textureFiles);
    }
    rectLights._setDefinedValues(intensities, colors);
    return rectLights;
}

void RectLight::setWidths(const array::Array& widths, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("inputs:width", widths, indices);
}

array::Array RectLight::getWidths(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("inputs:width", indices));
}

void RectLight::setHeights(const array::Array& heights, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("inputs:height", heights, indices);
}

array::Array RectLight::getHeights(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("inputs:height", indices));
}

void RectLight::setTextureFiles(const std::variant<std::string, std::vector<std::string>>& textureFiles,
                                const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("inputs:texture:file", _toInputValue(textureFiles), indices);
}

std::vector<std::string> RectLight::getTextureFiles(const std::optional<array::Array>& indices) const
{
    return std::get<std::vector<std::string>>(this->getAttributeValues("inputs:texture:file", indices));
}

array::Array RectLight::areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    return Prim(context, paths).isA("RectLight");
}

} // namespace lights
} // namespace prims
} // namespace client
} // namespace isaacsim
