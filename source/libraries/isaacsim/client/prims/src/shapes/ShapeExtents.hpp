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

#pragma once

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>

#include <cstdint>
#include <optional>
#include <string>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace shapes
{

class Shape;

namespace details
{

enum class ExtentGeometry
{
    eCube,
    eSphere,
    eConeOrCylinder,
    eCapsule,
    ePlane,
};

struct GeometryEdit
{
    std::string attribute;
    InputValueType values;
    interfaces::Query paths;
};

// Write a geometry edit with the bounds derived from it, or recompute the bounds from current geometry. An edit's
// bounds come from the edited values in memory and the other dimensions as read, and go in one batch with the edit;
// where the context refuses the batch with the scalar-fallback hint, the edit and then the bounds are written.
void writeExtents(const Shape& shape,
                  interfaces::IData& data,
                  ExtentGeometry geometry,
                  const std::optional<array::Array>& indices,
                  const std::optional<GeometryEdit>& edit = std::nullopt);

} // namespace details
} // namespace shapes
} // namespace prims
} // namespace client
} // namespace isaacsim
