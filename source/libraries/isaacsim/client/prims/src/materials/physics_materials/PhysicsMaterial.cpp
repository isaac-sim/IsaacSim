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
#include <isaacsim/client/prims/materials/physics_materials/PhysicsMaterial.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <memory>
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

PhysicsMaterial::PhysicsMaterial(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : Prim(std::move(context), paths, /*resolvePaths=*/true, "Material")
{
}

array::Array PhysicsMaterial::areOfType(const std::shared_ptr<interfaces::IContext>& context,
                                        const interfaces::Paths& paths)
{
    const Prim prims(context, paths);
    return prims.isA("Material") && (prims.hasApi("PhysicsMaterialAPI") || prims.hasApi("PhysxMaterialAPI") ||
                                     prims.hasApi("OmniPhysicsDeformableMaterialAPI"));
}

} // namespace physics_materials
} // namespace materials
} // namespace prims
} // namespace client
} // namespace isaacsim
