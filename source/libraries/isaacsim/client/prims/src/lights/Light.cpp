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
#include <isaacsim/client/prims/Xform.hpp>
#include <isaacsim/client/prims/lights/Light.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <utility>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace lights
{

Light::Light(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths, const std::string& typeName)
    : Xform(std::move(context), paths, typeName)
{
}

void Light::_setDefinedValues(const std::optional<array::Array>& intensities, const std::optional<ColorType>& colors) const
{
    if (intensities.has_value())
    {
        this->setIntensities(*intensities);
    }
    if (colors.has_value())
    {
        this->setColors(*colors);
    }
}

void Light::setIntensities(const array::Array& intensities, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("inputs:intensity", intensities, indices);
}

array::Array Light::getIntensities(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("inputs:intensity", indices));
}

void Light::setExposures(const array::Array& exposures, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("inputs:exposure", exposures, indices);
}

array::Array Light::getExposures(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("inputs:exposure", indices));
}

void Light::setMultipliers(const std::optional<array::Array>& diffuseMultipliers,
                           const std::optional<array::Array>& specularMultipliers,
                           const std::optional<array::Array>& indices) const
{
    details::requireAny({ diffuseMultipliers.has_value(), specularMultipliers.has_value() },
                        "'diffuse_multipliers' and 'specular_multipliers'");
    if (diffuseMultipliers.has_value())
    {
        this->setAttributeValues("inputs:diffuse", *diffuseMultipliers, indices);
    }
    if (specularMultipliers.has_value())
    {
        this->setAttributeValues("inputs:specular", *specularMultipliers, indices);
    }
}

std::tuple<array::Array, array::Array> Light::getMultipliers(const std::optional<array::Array>& indices) const
{
    return { std::get<array::Array>(this->getAttributeValues("inputs:diffuse", indices)),
             std::get<array::Array>(this->getAttributeValues("inputs:specular", indices)) };
}

void Light::setEnabledNormalizations(const array::Array& enabled, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("inputs:normalize", enabled, indices);
}

array::Array Light::getEnabledNormalizations(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("inputs:normalize", indices));
}

void Light::setEnabledColorTemperatures(const array::Array& enabled, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("inputs:enableColorTemperature", enabled, indices);
}

array::Array Light::getEnabledColorTemperatures(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("inputs:enableColorTemperature", indices));
}

void Light::setColorTemperatures(const array::Array& colorTemperatures, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("inputs:colorTemperature", colorTemperatures, indices);
}

array::Array Light::getColorTemperatures(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("inputs:colorTemperature", indices));
}

void Light::setColors(const ColorType& colors, const std::optional<array::Array>& indices) const
{
    // An empty selection writes nothing, whatever the colors.
    if (_resolveIndexedSize(indices) == 0)
    {
        return;
    }
    this->setAttributeValues("inputs:color", _resolveColors(colors, indices), indices);
}

array::Array Light::getColors(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("inputs:color", indices));
}

array::Array Light::areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    return Prim(context, paths).hasApi("LightAPI");
}

} // namespace lights
} // namespace prims
} // namespace client
} // namespace isaacsim
