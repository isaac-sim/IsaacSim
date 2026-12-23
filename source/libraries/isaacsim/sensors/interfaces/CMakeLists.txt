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

include(IsaacSimOvsensors)
isaacsim_find_ovsensors(isaacsim_sensors_interfaces)

isaacsim_add_group(NAME isaacsim_sensors_interfaces MODULES isaacsim.sensors.interfaces)
isaacsim_add_group_dependency(GROUP isaacsim_sensors_interfaces DEPENDS_ON isaacsim_common)

isaacsim_add_header_module(
    NAME isaacsim.sensors.interfaces
    PUBLIC_CPP_HEADERS
        isaacsim/sensors/interfaces/Sensor.hpp
        isaacsim/sensors/interfaces/SensorProvider.hpp
        isaacsim/sensors/interfaces/Strings.hpp
    PUBLIC_DEPENDENCIES
        isaacsim::common-array
        isaacsim::common-interfaces
    PACKAGE_DEPENDENCIES ovsensors
)
target_link_libraries(isaacsim-sensors-interfaces INTERFACE ovsensors::ovsensors_headers)

# The Python type of a ready provider, so a sensor library's binding can return one and a participant's binding can
# take it without either depending on the other.
isaacsim_add_nanobind(
    MODULE isaacsim.sensors.interfaces
    SOURCES bindings/python/Bindings.cpp
)

isaacsim_add_cpp_tests(
    MODULE isaacsim.sensors.interfaces
    SOURCES
        tests/cpp/TestInterfaces.cpp
)

isaacsim_add_python_tests(
    MODULE isaacsim.sensors.interfaces
    REQUIRES_BINDINGS
)
