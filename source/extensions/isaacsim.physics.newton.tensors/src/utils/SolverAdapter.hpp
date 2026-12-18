// SPDX-FileCopyrightText: Copyright (c) 2024-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

#include <pybind11/pybind11.h>

#include <utility>

namespace isaacsim
{
namespace physics
{
namespace newton
{
namespace tensors
{

/// Applies a solver-adapter tensor update while the caller holds the Python GIL.
/// The adapter reports whether captured work is invalidated; refresh the stage's
/// solver reference too, since a changed constraint layout may replace the solver.
/// Fetch the current adapter each time so tensor views do not retain stale adapters.
template <typename... Args>
inline void applySolverUpdate(const pybind11::object& stage, const char* operation, Args&&... args)
{
    pybind11::object adapter = stage.attr("solver_adapter");
    pybind11::object invalidateGraph = adapter.attr(operation)(std::forward<Args>(args)...);
    if (invalidateGraph.cast<bool>())
    {
        stage.attr("graph") = pybind11::none();
        stage.attr("solver") = adapter.attr("solver");
    }
}

} // namespace tensors
} // namespace newton
} // namespace physics
} // namespace isaacsim
