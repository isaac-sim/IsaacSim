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
#include <isaacsim/client/prims/materials/physics_materials/DeformableMaterial.hpp>
#include <isaacsim/client/prims/materials/physics_materials/VolumeDeformableMaterial.hpp>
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
namespace materials
{
namespace physics_materials
{

VolumeDeformableMaterial::VolumeDeformableMaterial(std::shared_ptr<interfaces::IContext> context,
                                                   const interfaces::Paths& paths)
    : DeformableMaterial(std::move(context), paths, /*surface=*/false)
{
}

VolumeDeformableMaterial VolumeDeformableMaterial::define(const std::shared_ptr<interfaces::IContext>& context,
                                                          const interfaces::Paths& paths,
                                                          const std::optional<array::Array>& staticFrictions,
                                                          const std::optional<array::Array>& dynamicFrictions,
                                                          const std::optional<array::Array>& youngsModuli,
                                                          const std::optional<array::Array>& poissonsRatios,
                                                          const std::optional<array::Array>& densities)
{
    VolumeDeformableMaterial materials(context, _defineDeformableMaterials(context, paths, /*surface=*/false));
    materials._initialize(staticFrictions, dynamicFrictions, youngsModuli, poissonsRatios, densities);
    return materials;
}

array::Array VolumeDeformableMaterial::areOfType(const std::shared_ptr<interfaces::IContext>& context,
                                                 const interfaces::Paths& paths)
{
    return _areOfType(Prim(context, paths), /*surface=*/false);
}

} // namespace physics_materials
} // namespace materials
} // namespace prims
} // namespace client
} // namespace isaacsim
