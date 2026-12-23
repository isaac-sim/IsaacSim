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

if(NOT BUILD_TESTING OR ISAACSIM_ENABLE_PYTHON_BINDINGS)
    return()
endif()

# Shared test fixtures, one target per consumer set, each declaring what its headers include. The participant and
# integration tests link the OVStage scene (ImuStage.hpp); the physics sensor and integration tests link the mock
# context and warm-up sensor (MockSimulationData.hpp, WarmupSensor.hpp). The integration suite links both through
# isaacsim-sensors-integration, its module target.
add_library(isaacsim-sensors-integration-stage INTERFACE)
target_include_directories(isaacsim-sensors-integration-stage INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/tests/include"
    "${ISAACSIM_LIBRARIES_DIR}/testing/cpp"
)
target_link_libraries(isaacsim-sensors-integration-stage INTERFACE
    doctest::doctest
    isaacsim::common-array
    isaacsim::common-interfaces
    isaacsim::common-ovstage
    isaacsim::sensors-outputs
    isaacsim::usd-ovstage
    ovstage::ovstage
)

add_library(isaacsim-sensors-integration-mocks INTERFACE)
target_include_directories(isaacsim-sensors-integration-mocks INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/tests/include")
target_link_libraries(isaacsim-sensors-integration-mocks INTERFACE
    isaacsim::common-array
    isaacsim::common-interfaces
    isaacsim::sensors-interfaces
    isaacsim::sensors-models
)

add_library(isaacsim-sensors-integration INTERFACE)
target_link_libraries(isaacsim-sensors-integration INTERFACE
    isaacsim-sensors-integration-mocks
    isaacsim-sensors-integration-stage
)

if(NOT TARGET isaacsim::sensors-participant OR NOT TARGET isaacsim::sensors-physics-sensor)
    return()
endif()

isaacsim_add_cpp_tests(
    MODULE isaacsim.sensors.integration
    SOURCES
        tests/cpp/FaultInjection.cpp
        tests/cpp/TestSensorParticipant.cpp
    DEPENDENCIES
        isaacsim::sensors-outputs
        isaacsim::sensors-participant
        isaacsim::sensors-physics-sensor
        isaacsim::simulation
        isaacsim::usd-ovstage
        ovstage::ovstage
    LABELS integration isaacsim.sensors.participant isaacsim.sensors.physics.sensor
)

include(IsaacSimOvsensors)
isaacsim_ovsensors_test_runtime_path(tests-isaacsim-sensors-integration)
