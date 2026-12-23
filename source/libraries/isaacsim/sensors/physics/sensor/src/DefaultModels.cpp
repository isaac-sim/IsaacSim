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

#include "isaacsim/sensors/physics/sensor/DefaultModels.hpp"

#include <isaacsim/sensors/interfaces/Sensor.hpp>
#include <isaacsim/sensors/physics/sensor/contact/ContactSensor.hpp>
#include <isaacsim/sensors/physics/sensor/imu/ImuSensor.hpp>
#include <isaacsim/sensors/physics/sensor/joint_state/JointStateSensor.hpp>

#include <memory>

namespace isaacsim
{
namespace sensors
{
namespace physics
{
namespace sensor
{

interfaces::SensorModels defaultModels()
{
    return { std::make_shared<Imu>(), std::make_shared<JointState>(), std::make_shared<Contact>() };
}

} // namespace sensor
} // namespace physics
} // namespace sensors
} // namespace isaacsim
