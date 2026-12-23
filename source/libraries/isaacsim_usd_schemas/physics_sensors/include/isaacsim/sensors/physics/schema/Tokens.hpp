// SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

#include <pxr/base/tf/token.h>

namespace isaacsim
{
namespace sensors
{
namespace physics
{
namespace schema
{

/** @brief Prim type shared by physics and RTX sensors. */
inline const pxr::TfToken g_kOmniSensorType{ "OmniSensor" };
/** @brief Contact sensor prim type retained for existing USD assets. */
inline const pxr::TfToken g_kIsaacContactSensorType{ "IsaacContactSensor" };
/** @brief IMU sensor prim type retained for existing USD assets. */
inline const pxr::TfToken g_kIsaacImuSensorType{ "IsaacImuSensor" };
/** @brief Joint state sensor prim type. */
inline const pxr::TfToken g_kIsaacJointStateSensorType{ "IsaacJointStateSensor" };
/** @brief Physics raycast sensor prim type retained for existing USD assets. */
inline const pxr::TfToken g_kIsaacRaycastSensorType{ "IsaacRaycastSensor" };
/** @brief Common physics sensor API. */
inline const pxr::TfToken g_kIsaacPhysicsSensorAPI{ "IsaacPhysicsSensorAPI" };
/** @brief Contact sensor API. */
inline const pxr::TfToken g_kIsaacContactSensorAPI{ "IsaacContactSensorAPI" };
/** @brief IMU sensor API. */
inline const pxr::TfToken g_kIsaacImuSensorAPI{ "IsaacImuSensorAPI" };
/** @brief Joint state sensor API. */
inline const pxr::TfToken g_kIsaacJointStateSensorAPI{ "IsaacJointStateSensorAPI" };
/** @brief Physics raycast sensor API. */
inline const pxr::TfToken g_kIsaacRaycastSensorAPI{ "IsaacRaycastSensorAPI" };

} // namespace schema
} // namespace physics
} // namespace sensors
} // namespace isaacsim
