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
#include <isaacsim/client/prims/lights/DiskLight.hpp>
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

DiskLight::DiskLight(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : Light(std::move(context), paths, /*typeName=*/"DiskLight")
{
}

DiskLight DiskLight::define(const std::shared_ptr<interfaces::IContext>& context,
                            const interfaces::Paths& paths,
                            const std::optional<array::Array>& radii,
                            const std::optional<array::Array>& intensities,
                            const std::optional<ColorType>& colors)
{
    DiskLight diskLights(context, _definePrims(context, paths, "DiskLight"));
    diskLights.resetXformOpProperties();
    if (radii.has_value())
    {
        diskLights.setRadii(*radii);
    }
    diskLights._setDefinedValues(intensities, colors);
    return diskLights;
}

void DiskLight::setRadii(const array::Array& radii, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("inputs:radius", radii, indices);
}

array::Array DiskLight::getRadii(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("inputs:radius", indices));
}

array::Array DiskLight::areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    return Prim(context, paths).isA("DiskLight");
}

} // namespace lights
} // namespace prims
} // namespace client
} // namespace isaacsim
