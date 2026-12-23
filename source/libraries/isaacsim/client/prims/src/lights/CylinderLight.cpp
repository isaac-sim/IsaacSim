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
#include <isaacsim/client/prims/lights/CylinderLight.hpp>
#include <isaacsim/client/prims/lights/Light.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <memory>
#include <optional>
#include <utility>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace lights
{

CylinderLight::CylinderLight(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : Light(std::move(context), paths, /*typeName=*/"CylinderLight")
{
}

CylinderLight CylinderLight::define(const std::shared_ptr<interfaces::IContext>& context,
                                    const interfaces::Paths& paths,
                                    const std::optional<array::Array>& radii,
                                    const std::optional<array::Array>& lengths,
                                    const std::optional<array::Array>& intensities,
                                    const std::optional<ColorType>& colors)
{
    CylinderLight cylinderLights(context, _definePrims(context, paths, "CylinderLight"));
    cylinderLights.resetXformOpProperties();
    if (radii.has_value())
    {
        cylinderLights.setRadii(*radii);
    }
    if (lengths.has_value())
    {
        cylinderLights.setLengths(*lengths);
    }
    cylinderLights._setDefinedValues(intensities, colors);
    return cylinderLights;
}

void CylinderLight::setRadii(const array::Array& radii, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("inputs:radius", radii, indices);
}

array::Array CylinderLight::getRadii(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("inputs:radius", indices));
}

void CylinderLight::setLengths(const array::Array& lengths, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("inputs:length", lengths, indices);
}

array::Array CylinderLight::getLengths(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("inputs:length", indices));
}

void CylinderLight::setEnabledTreatAsLines(const array::Array& enabled, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("treatAsLine", enabled, indices);
}

array::Array CylinderLight::getEnabledTreatAsLines(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("treatAsLine", indices));
}

array::Array CylinderLight::areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    return Prim(context, paths).isA("CylinderLight");
}

} // namespace lights
} // namespace prims
} // namespace client
} // namespace isaacsim
