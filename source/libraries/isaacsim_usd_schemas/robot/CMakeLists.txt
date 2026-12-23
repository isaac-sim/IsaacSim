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
    NAME isaacsim_robot_schema
    MODULE_PREFIX usd.schema
    MODULES
        usd.schema.isaac
)

# OVStage consumers register the generated resources with their own USD runtime, so stage queries find IsaacRobotAPI.
isaacsim_add_usd_schema_module(
    NAME usd.schema.isaac
    NATIVE_RESOURCES
    PYTHON_IMPORTS
        usd.schema.isaac
    SCHEMAS
        usd/schema/isaac/robot_schema/RobotSchema.usda
    PUBLIC_CPP_HEADERS
        isaacsim/robot/schema/robot_schema.hpp
        isaacsim/robot/schema/utils.hpp
    OUTPUT_RESOURCE_DIRECTORIES schema_directories
    OUTPUT_STAGE_TARGET schema_target
)

list(GET schema_directories 0 schema_directory)
set(ISAACSIM_ROBOT_SCHEMA_DIR "${schema_directory}" PARENT_SCOPE)
set(ISAACSIM_ROBOT_SCHEMA_TARGET "${schema_target}" PARENT_SCOPE)

isaacsim_add_python_tests(
    MODULE usd.schema.isaac
    LABELS
        schema
)
