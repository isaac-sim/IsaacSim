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
#include <isaacsim/client/prims/lights/DomeLight.hpp>
#include <isaacsim/client/prims/lights/Light.hpp>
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

DomeLight::DomeLight(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : Light(std::move(context), paths, /*typeName=*/"DomeLight")
{
}

DomeLight DomeLight::define(const std::shared_ptr<interfaces::IContext>& context,
                            const interfaces::Paths& paths,
                            const std::optional<array::Array>& guideRadii,
                            const std::optional<std::variant<std::string, std::vector<std::string>>>& textureFiles,
                            const std::optional<std::variant<std::string, std::vector<std::string>>>& textureFormats,
                            const std::optional<array::Array>& intensities,
                            const std::optional<ColorType>& colors)
{
    DomeLight domeLights(context, _definePrims(context, paths, "DomeLight"));
    domeLights.resetXformOpProperties();
    if (guideRadii.has_value())
    {
        domeLights.setGuideRadii(*guideRadii);
    }
    if (textureFiles.has_value())
    {
        domeLights.setTextureFiles(*textureFiles);
    }
    if (textureFormats.has_value())
    {
        domeLights.setTextureFormats(*textureFormats);
    }
    domeLights._setDefinedValues(intensities, colors);
    return domeLights;
}

void DomeLight::setGuideRadii(const array::Array& radii, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("guideRadius", radii, indices);
}

array::Array DomeLight::getGuideRadii(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("guideRadius", indices));
}

void DomeLight::setTextureFiles(const std::variant<std::string, std::vector<std::string>>& textureFiles,
                                const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("inputs:texture:file", _toInputValue(textureFiles), indices);
}

std::vector<std::string> DomeLight::getTextureFiles(const std::optional<array::Array>& indices) const
{
    return std::get<std::vector<std::string>>(this->getAttributeValues("inputs:texture:file", indices));
}

void DomeLight::setTextureFormats(const std::variant<std::string, std::vector<std::string>>& textureFormats,
                                  const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("inputs:texture:format", _toInputValue(textureFormats), indices);
}

std::vector<std::string> DomeLight::getTextureFormats(const std::optional<array::Array>& indices) const
{
    return std::get<std::vector<std::string>>(this->getAttributeValues("inputs:texture:format", indices));
}

array::Array DomeLight::areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    return Prim(context, paths).isA("DomeLight");
}

} // namespace lights
} // namespace prims
} // namespace client
} // namespace isaacsim
