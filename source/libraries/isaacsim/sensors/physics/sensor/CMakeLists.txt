# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# The IMU, noisy IMU, joint state and contact sensor models adapt isaacsim.sensors.models to the shared
# isaacsim.sensors.interfaces contracts. This module reads rigid bodies, articulations and contacts through a simulation data
# context and validates model arguments. makePhysicsProvider (PhysicsSensors.hpp) creates the physics provider that a
# sensor participant runs, so it links the provider. It links no physics engine; the models alone work with any
# provider.
isaacsim_add_module(
    NAME isaacsim.sensors.physics.sensor
    EXPORT_HEADER isaacsim/sensors/physics/sensor/Export.h
    EXPORT_MACRO ISAACSIM_SENSORS_PHYSICS_SENSOR_API
    PUBLIC_CPP_HEADERS
        isaacsim/sensors/physics/sensor/DefaultModels.hpp
        isaacsim/sensors/physics/sensor/PhysicsSensors.hpp
        isaacsim/sensors/physics/sensor/contact/ContactSensor.hpp
        isaacsim/sensors/physics/sensor/imu/ImuSensor.hpp
        isaacsim/sensors/physics/sensor/joint_state/JointStateSensor.hpp
    PUBLIC_DEPENDENCIES
        isaacsim::common-array
        isaacsim::common-interfaces
        isaacsim::sensors-models
        isaacsim::sensors-interfaces
    PACKAGE_DEPENDENCIES
        ovsensors
    PRIVATE_DEPENDENCIES
        isaacsim::client-prims
        isaacsim::client-utils
        isaacsim::common-logging
        isaacsim::common-math
        isaacsim::sensors-physics-providers
    SOURCES
        src/DefaultModels.cpp
        src/PhysicsSensors.cpp
        src/contact/ContactSensor.cpp
        src/imu/ImuSensor.cpp
        src/joint_state/JointStateSensor.cpp
)

target_link_libraries(isaacsim-sensors-physics-sensor PUBLIC ovsensors::ovsensors_headers)

isaacsim_add_instrumentation(MODULE isaacsim.sensors.physics.sensor RUNTIME_OWNER isaacsim_common)

# A real physics context holds engine registrations in process-wide state, which the Python bindings share.
isaacsim_add_cpp_tests(
    MODULE isaacsim.sensors.physics.sensor
    REQUIRES_NO_BINDINGS
    SOURCES
        tests/cpp/TestContactSensorEngine.cpp
        tests/cpp/TestImuSensor.cpp
        tests/cpp/TestImuSensorEngine.cpp
        tests/cpp/TestJointStateSensorEngine.cpp
        tests/cpp/TestPhysicsProvider.cpp
        tests/cpp/TestPhysicsSensors.cpp
        tests/cpp/TestUtilities.cpp
    DEPENDENCIES
        isaacsim-sensors-integration-mocks
        isaacsim::client-prims
        isaacsim::client-stage
        isaacsim::client-utils
        isaacsim::common-array
        isaacsim::common-interfaces
        isaacsim::common-logging
        isaacsim::context-local
        isaacsim::context-physics
        isaacsim::physics-manager
        isaacsim::physics-registration
        isaacsim::sensors-physics-providers
)

isaacsim_add_nanobind(
    MODULE isaacsim.sensors.physics.sensor
    SOURCES bindings/python/Bindings.cpp
    STUB_PRELOADS
        isaacsim.common.exceptions
        isaacsim.common.interfaces
        isaacsim.sensors.interfaces
)

isaacsim_add_python_tests(
    MODULE isaacsim.sensors.physics.sensor
    REQUIRES_BINDINGS
)
