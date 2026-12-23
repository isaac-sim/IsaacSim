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
#include <isaacsim/client/prims/lights/DistantLight.hpp>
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

DistantLight::DistantLight(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : Light(std::move(context), paths, /*typeName=*/"DistantLight")
{
}

DistantLight DistantLight::define(const std::shared_ptr<interfaces::IContext>& context,
                                  const interfaces::Paths& paths,
                                  const std::optional<array::Array>& angles,
                                  const std::optional<array::Array>& intensities,
                                  const std::optional<ColorType>& colors)
{
    DistantLight distantLights(context, _definePrims(context, paths, "DistantLight"));
    distantLights.resetXformOpProperties();
    if (angles.has_value())
    {
        distantLights.setAngles(*angles);
    }
    distantLights._setDefinedValues(intensities, colors);
    return distantLights;
}

void DistantLight::setAngles(const array::Array& angles, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("inputs:angle", angles, indices);
}

array::Array DistantLight::getAngles(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("inputs:angle", indices));
}

array::Array DistantLight::areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    return Prim(context, paths).isA("DistantLight");
}

} // namespace lights
} // namespace prims
} // namespace client
} // namespace isaacsim
