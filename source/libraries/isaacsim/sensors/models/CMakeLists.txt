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

isaacsim_add_group(NAME isaacsim_sensors_models MODULES isaacsim.sensors.models)
isaacsim_add_group_dependency(GROUP isaacsim_sensors_models DEPENDS_ON isaacsim_common)

# Measurement models: the ideal IMU, the noisy IMU and the IMU filter, with the rigid-body state and noise helpers they use,
# the joint state that the joint state sensor reads, and the contact records with the readings of the contact sensor.
# The module is plain math over isaacsim.common.array. It reads no engine and links no ovsensors headers.

isaacsim_add_module(
    NAME isaacsim.sensors.models
    EXPORT_HEADER isaacsim/sensors/models/Export.h
    EXPORT_MACRO ISAACSIM_SENSORS_MODELS_API
    PUBLIC_CPP_HEADERS
        isaacsim/sensors/models/Noise.hpp
        isaacsim/sensors/models/RigidBodyState.hpp
        isaacsim/sensors/models/RigidBodyStates.hpp
        isaacsim/sensors/models/contact/ContactModel.hpp
        isaacsim/sensors/models/imu/ImuFilter.hpp
        isaacsim/sensors/models/imu/ImuModel.hpp
        isaacsim/sensors/models/imu/NoisyImuModel.hpp
        isaacsim/sensors/models/joint_state/JointStateSample.hpp
    PUBLIC_DEPENDENCIES
        isaacsim::common-array
    PRIVATE_DEPENDENCIES
        isaacsim::common-math
    SOURCES
        src/contact/ContactModel.cpp
        src/imu/ImuFilter.cpp
        src/imu/ImuModel.cpp
        src/imu/NoisyImuModel.cpp
)

isaacsim_add_cpp_tests(
    MODULE isaacsim.sensors.models
    SOURCES
        tests/cpp/TestContact.cpp
        tests/cpp/TestHelpers.cpp
        tests/cpp/TestImu.cpp
    DEPENDENCIES
        isaacsim::common-array
)

# Python binding: the same C++ models over Warp arrays (zero-copy through DLPack), on CPU or CUDA.
isaacsim_add_nanobind(
    MODULE isaacsim.sensors.models
    SOURCES bindings/python/Bindings.cpp
)

isaacsim_add_python_tests(
    MODULE isaacsim.sensors.models
    REQUIRES_BINDINGS
)
