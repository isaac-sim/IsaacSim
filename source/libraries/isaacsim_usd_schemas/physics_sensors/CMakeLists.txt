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
    NAME isaacsim_physics_sensor_schema
    MODULE_PREFIX isaacsim.sensors.physics
    MODULES
        isaacsim.sensors.physics.schema
)

isaacsim_add_usd_schema_module(
    NAME isaacsim.sensors.physics.schema
    NATIVE_RESOURCES
    PYTHON_IMPORTS
        isaacsim.sensors.physics.schema
    SCHEMAS
        isaacsim/sensors/physics/schema/sensor_schema/SensorSchema.usda
    PLUGIN_DEPENDENCIES
        "${ISAACSIM_OVRTX_SCHEMA_DIR}/omni_sensors"
    PUBLIC_CPP_HEADERS
        isaacsim/sensors/physics/schema/Tokens.hpp
    OUTPUT_RESOURCE_DIRECTORIES schema_directories
    OUTPUT_STAGE_TARGET schema_target
)

list(GET schema_directories 0 schema_directory)
set(ISAACSIM_PHYSICS_SENSOR_SCHEMA_DIR "${schema_directory}" PARENT_SCOPE)
set(ISAACSIM_PHYSICS_SENSOR_SCHEMA_TARGET "${schema_target}" PARENT_SCOPE)
set(ISAACSIM_PHYSICS_SENSOR_SCHEMA_MANIFEST "${schema_directory}/plugInfo.json" PARENT_SCOPE)

isaacsim_add_python_tests(
    MODULE isaacsim.sensors.physics.schema
    LABELS
        schema
)
