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
    NAME isaacsim_virtual_gantry_schema
    MODULE_PREFIX isaacsim.robot_setup
    MODULES
        isaacsim.robot_setup.virtual_gantry_schema
)

isaacsim_add_usd_schema_module(
    NAME isaacsim.robot_setup.virtual_gantry_schema
    PYTHON_IMPORTS
        isaacsim.robot_setup.virtual_gantry_schema
    SCHEMAS
        isaacsim/robot_setup/virtual_gantry_schema/virtual_gantry_schema/VirtualGantrySchema.usda
)

isaacsim_add_python_tests(
    MODULE isaacsim.robot_setup.virtual_gantry_schema
    LABELS
        schema
)
