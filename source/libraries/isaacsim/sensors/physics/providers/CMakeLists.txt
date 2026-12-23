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

# Physics-backed ovsensors provider: the shared skeleton, which serves sensors that read rigid bodies
# through a simulation data context (see isaacsim.sensors.physics.sensor). It links no physics engine. Only the
# public C headers of ovsensors are needed. The group CMakeLists finds ovsensors.

isaacsim_add_module(
    NAME isaacsim.sensors.physics.providers
    EXPORT_HEADER isaacsim/sensors/physics/providers/Export.h
    EXPORT_MACRO ISAACSIM_SENSORS_PHYSICS_PROVIDERS_API
    PUBLIC_CPP_HEADERS
        isaacsim/sensors/physics/providers/PhysicsProvider.hpp
    PUBLIC_DEPENDENCIES
        isaacsim::common-interfaces
        isaacsim::sensors-interfaces
    PACKAGE_DEPENDENCIES
        ovsensors
    PRIVATE_DEPENDENCIES
        isaacsim::common-array
        isaacsim::common-string
    SOURCES
        src/PhysicsProvider.cpp
)

isaacsim_add_instrumentation(MODULE isaacsim.sensors.physics.providers RUNTIME_OWNER isaacsim_common)

set(_sensors_providers_target isaacsim-sensors-physics-providers)
# The sensor headers expose the ovsensors C types, so consumers need the headers too.
target_link_libraries(${_sensors_providers_target} PUBLIC ovsensors::ovsensors_headers)
