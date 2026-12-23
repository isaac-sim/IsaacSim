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

isaacsim_add_group(
    NAME isaacsim_sensors_outputs
    MODULES
        isaacsim.sensors.outputs
)

isaacsim_add_group_dependency(GROUP isaacsim_sensors_outputs DEPENDS_ON isaacsim_common)

# The runtime output attributes of sensors: their names and encoding, and the reader of current frames. It needs no
# sensor runtime, so readers of the attributes depend on it alone.
isaacsim_add_module(
    NAME isaacsim.sensors.outputs
    EXPORT_HEADER isaacsim/sensors/outputs/Export.h
    EXPORT_MACRO ISAACSIM_SENSORS_OUTPUTS_API
    PUBLIC_CPP_HEADERS
        isaacsim/sensors/outputs/OutputFrames.hpp
        isaacsim/sensors/outputs/details/OutputAttributes.hpp
    PUBLIC_DEPENDENCIES
        isaacsim::common-array
        isaacsim::common-interfaces
    SOURCES
        src/OutputAttributes.cpp
        src/OutputFrames.cpp
)

isaacsim_add_instrumentation(MODULE isaacsim.sensors.outputs RUNTIME_OWNER isaacsim_common)

isaacsim_add_cpp_tests(
    MODULE isaacsim.sensors.outputs
    REQUIRES_NO_BINDINGS
    SOURCES
        tests/cpp/TestOutputFrames.cpp
    DEPENDENCIES
        isaacsim::common-interfaces
        isaacsim::common-ovstage
)

isaacsim_add_nanobind(
    MODULE isaacsim.sensors.outputs
    SOURCES bindings/python/Bindings.cpp
    STUB_PRELOADS
        isaacsim.common.exceptions
        isaacsim.common.interfaces
)

# The frame tests write frames through a simulation over an OVStage context and read them back through a local one.
isaacsim_add_python_tests(
    MODULE isaacsim.sensors.outputs
    REQUIRES_BINDINGS
    TEST_DEPENDENCIES
        stage-isaacsim-context-local-python
        stage-isaacsim-context-usd-python
        stage-isaacsim-simulation-python
        stage-isaacsim-usd-ovstage-python
)
