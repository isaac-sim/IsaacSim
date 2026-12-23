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

#include <isaacsim/client/prims/physics/DeformableBody.hpp>
#include <isaacsim/client/prims/physics/SurfaceDeformableBody.hpp>
#include <isaacsim/common/array/Array.hpp>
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
namespace physics
{

SurfaceDeformableBody::SurfaceDeformableBody(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : DeformableBody(std::move(context), paths, Kind::eSurface)
{
}

SurfaceDeformableBody SurfaceDeformableBody::apply(const std::shared_ptr<interfaces::IContext>& context,
                                                   const interfaces::Paths& paths)
{
    SurfaceDeformableBody bodies(context, paths);
    bodies._applyDeformableSchemas();
    return bodies;
}

array::Array SurfaceDeformableBody::areOfType(const std::shared_ptr<interfaces::IContext>& context,
                                              const interfaces::Paths& paths)
{
    return _areOfType(context, paths, Kind::eSurface);
}

} // namespace physics
} // namespace prims
} // namespace client
} // namespace isaacsim
