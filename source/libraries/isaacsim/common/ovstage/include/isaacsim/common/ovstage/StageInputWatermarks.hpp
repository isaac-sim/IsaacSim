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

#include <string_view>

namespace isaacsim
{
namespace common
{
namespace ovstage
{

/** @brief Absolute path of the prim reserved for a stage's input watermark record. */
inline constexpr char g_kStageInputWatermarksPrimPath[] = "/_IsaacSimStageInputs";

/** @brief Attribute name reserved for a stage's input watermark record. */
inline constexpr char g_kStageInputWatermarksAttribute[] = "_isaacsim:stageInputWatermarks";

/**
 * @brief Report whether a stored attribute name holds data that is not scene input.
 * @details Rendered frames (`isaacsim:render:frame` and names under `isaacsim:render:frame:`), sensor frames and
 * outputs (names under `sensor:frame:` and `sensor:output:`), and viewport pick requests and results
 * (`isaacsim:viewport:pickRequest` and `isaacsim:viewport:pickResult`) are outputs of rendering and sensing. Body
 * velocities (`physics:velocity` and `physics:angularVelocity`) and articulation state (`articulation:dof-positions`,
 * `articulation:dof-velocities`, `articulation:dof-projected-joint-forces` and `articulation:root-velocities`) are the
 * values physics computes during a run, which it publishes into the stage
 * (common::interfaces::details::isPhysicsOutputName()). No renderer reads any of them as part of the scene. The
 * comparison is exact and case-sensitive.
 * @param[in] name Attribute name as the stage stores it.
 * @return True for one of the names above; false for every other name, including an empty one.
 */
constexpr bool isNonSceneStoredName(std::string_view name) noexcept
{
    const auto startsWith = [name](std::string_view prefix) { return name.substr(0, prefix.size()) == prefix; };
    return name == "isaacsim:render:frame" || startsWith("isaacsim:render:frame:") || startsWith("sensor:frame:") ||
           startsWith("sensor:output:") || name == "isaacsim:viewport:pickRequest" ||
           name == "isaacsim:viewport:pickResult" || name == "physics:velocity" || name == "physics:angularVelocity" ||
           name == "articulation:dof-positions" || name == "articulation:dof-velocities" ||
           name == "articulation:dof-projected-joint-forces" || name == "articulation:root-velocities";
}

} // namespace ovstage
} // namespace common
} // namespace isaacsim
