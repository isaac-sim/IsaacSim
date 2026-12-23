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

# Skipped when ovsensors is not complete: without it there is nothing to run.
include(IsaacSimOvsensors)
isaacsim_find_ovsensors(isaacsim_sensors_participant)

isaacsim_add_group(
    NAME isaacsim_sensors_participant
    MODULES
        isaacsim.sensors.participant
)

foreach(_sensors_dependency IN ITEMS
    isaacsim_common
    isaacsim_usd
    isaacsim_sensors_interfaces
    isaacsim_sensors_outputs
)
    isaacsim_add_group_dependency(
        GROUP isaacsim_sensors_participant
        DEPENDS_ON ${_sensors_dependency}
    )
endforeach()

# Simulation participant that runs ovsensors providers, at its own rate or when its producers publish, and writes the
# samples to stage attributes, with its Python binding. It depends on no sensor library: a library creates its provider
# and hands it over as an isaacsim.sensors.interfaces SensorProvider, keyed by the token that RenderProducts route by.

# libovsensors comes from the ovsensors package the group found: the shared library in its bin/ directory on Linux, and
# the import library in its lib/ directory on Windows, where the DLL is in bin/.
find_library(_ovsensors_library NAMES ovsensors
    PATHS "${ISAACSIM_OVSENSORS_PACKAGE_DIR}/bin" "${ISAACSIM_OVSENSORS_PACKAGE_DIR}/lib" NO_DEFAULT_PATH REQUIRED)

isaacsim_add_module(
    NAME isaacsim.sensors.participant
    EXPORT_HEADER isaacsim/sensors/participant/Export.h
    EXPORT_MACRO ISAACSIM_SENSORS_PARTICIPANT_API
    PUBLIC_CPP_HEADERS
        isaacsim/sensors/participant/SensorParticipant.hpp
    PUBLIC_DEPENDENCIES
        isaacsim::common-interfaces
        isaacsim::common-ovstage
        isaacsim::sensors-interfaces
        isaacsim::usd-ovstage
    PACKAGE_DEPENDENCIES
        ovsensors
    PRIVATE_DEPENDENCIES
        isaacsim::common-array
        isaacsim::common-logging
        isaacsim::sensors-outputs
    SOURCES
        src/CreateParticipant.cpp
        src/OutputStream.cpp
        src/SensorParticipant.cpp
        src/SensorOutputPublisher.cpp
)

isaacsim_add_instrumentation(MODULE isaacsim.sensors.participant RUNTIME_OWNER isaacsim_common)

set(_sensors_participant_target isaacsim-sensors-participant)
target_link_libraries(${_sensors_participant_target}
    PUBLIC ovsensors::ovsensors_headers
    PRIVATE "${_ovsensors_library}"
)
# Append, so the module's own $ORIGIN entry stays.
set_property(TARGET ${_sensors_participant_target} APPEND PROPERTY BUILD_RPATH "${ISAACSIM_OVSENSORS_PACKAGE_DIR}/bin")
# The installed module needs the ovsensors runtime, which the ovsensors package provides outside the install prefix, so
# the install contract's consumers run with its bin/ directory on the library path.
set_property(TARGET ${_sensors_participant_target} PROPERTY
    ISAACSIM_INSTALL_CONTRACT_RUNTIME_DIRECTORIES "${ISAACSIM_OVSENSORS_PACKAGE_DIR}/bin")

isaacsim_add_cpp_tests(
    MODULE isaacsim.sensors.participant
    REQUIRES_NO_BINDINGS
    SOURCES
        tests/cpp/TestOutputStream.cpp
        tests/cpp/TestSensorParticipant.cpp
    DEPENDENCIES
        isaacsim-sensors-integration-stage
        isaacsim::common-array
        isaacsim::common-interfaces
        isaacsim::sensors-outputs
        isaacsim::usd-ovstage
        ovstage::ovstage
)

isaacsim_add_nanobind(
    MODULE isaacsim.sensors.participant
    SOURCES bindings/python/Bindings.cpp
    STUB_PRELOADS
        isaacsim.common.exceptions
        isaacsim.common.interfaces
        isaacsim.sensors.interfaces
)

isaacsim_add_python_tests(
    MODULE isaacsim.sensors.participant
    REQUIRES_BINDINGS
    TEST_DEPENDENCIES
        stage-isaacsim-context-local-python
)

if(TARGET tests-isaacsim-sensors-participant)
    isaacsim_ovsensors_test_runtime_path(tests-isaacsim-sensors-participant)
endif()
